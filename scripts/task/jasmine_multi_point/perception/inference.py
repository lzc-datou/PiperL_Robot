"""Isolated YOLO26s + BoT-SORT worker, one fresh tracking session per connection.

The wire protocol accepts only a monotonically increasing frame number and raw
640x480 BGR pixels. No poses, selection hints or Python pickle on this channel.
"""

import argparse
import errno
import fcntl
import gc
import hashlib
import json
import mmap
import os
import select
import stat
import struct
import subprocess
import tempfile
import time
import zlib
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from ..paths import ROOT

HOME = ROOT / 'outputs/jasmine'
CHANNEL = HOME / 'inference'
FRAME = (480, 640, 3)
FRAME_BYTES = int(np.prod(FRAME))
TRANSPORT = 'bgr_mmap_crc32_v1'


class Channel:
    """Two private local FIFOs, one client at a time. No ROS/network access."""

    def __init__(self, address, server=False, timeout=5.0):
        self.timeout = timeout
        self.address = address
        self.lock = open(address / ('server.lock' if server else 'client.lock'), 'a')
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.rx, self.tx = (
            (address / 'images', address / 'results') if server else (address / 'results', address / 'images')
        )
        for path in (self.rx, self.tx):
            if server and not path.exists():
                os.mkfifo(path, 0o600)
            if not stat.S_ISFIFO(path.lstat().st_mode):
                raise ValueError('非本地推理管道')
        self.reader = self.writer = None

    def connect(self):
        self.reader = os.open(self.rx, os.O_RDONLY | os.O_NONBLOCK)
        # A preceding session may still be releasing its tracker. This wait is
        # limited to the initial handshake and never extends any camera deadline.
        deadline = time.monotonic() + self.timeout
        while True:
            try:
                self.writer = os.open(self.tx, os.O_WRONLY | os.O_NONBLOCK)
                return
            except OSError as exc:
                if exc.errno != errno.ENXIO:
                    raise
                if time.monotonic() >= deadline:
                    raise TimeoutError('等待推理进程重新打开管道超时') from exc
                time.sleep(0.01)

    def accept(self):
        self.reader = os.open(self.rx, os.O_RDONLY)
        self.writer = os.open(self.tx, os.O_WRONLY | os.O_NONBLOCK)

    def read(self, n):
        data = bytearray()
        end = time.monotonic() + self.timeout
        while len(data) < n:
            if not select.select([self.reader], [], [], max(0.0, end - time.monotonic()))[0]:
                raise TimeoutError('推理响应超时')
            chunk = os.read(self.reader, n - len(data))
            if not chunk:
                raise EOFError
            data.extend(chunk)
        return data

    def sendall(self, data):
        view = memoryview(data).cast('B')
        end = time.monotonic() + self.timeout
        while len(view):
            if not select.select([], [self.writer], [], max(0.0, end - time.monotonic()))[1]:
                raise TimeoutError('推理写入超时')
            view = view[os.write(self.writer, view) :]

    def close(self):
        for fd in (self.reader, self.writer):
            if fd is not None:
                os.close(fd)
        self.reader = self.writer = None

    def disconnect(self):
        # Do not let a second writer obscure EOF for the previous session.
        if self.writer is not None:
            os.close(self.writer)
            self.writer = None
            if self.reader is not None:
                select.select([self.reader], [], [], 1.0)
        self.close()
        self.lock.close()


def packet(sock, obj):
    raw = json.dumps(obj, allow_nan=False).encode()
    sock.sendall(struct.pack('!I', len(raw)) + raw)


def receive(sock):
    (n,) = struct.unpack('!I', sock.read(4))
    if not 0 < n < 1 << 20:
        raise ValueError('推理输出长度异常')
    return json.loads(sock.read(n))


@contextmanager
def session_frame(directory):
    """One private slot per connection. Never let a new writer modify an old session."""
    with tempfile.NamedTemporaryFile(dir=directory, prefix='bgr_', suffix='.slot') as f:
        os.ftruncate(f.fileno(), FRAME_BYTES)
        with mmap.mmap(f.fileno(), FRAME_BYTES, access=mmap.ACCESS_READ) as slot:
            yield Path(f.name).name, slot


def writable_slot(directory, name):
    if (
        not isinstance(name, str)
        or Path(name).name != name
        or not name.startswith('bgr_')
        or not name.endswith('.slot')
    ):
        raise ValueError('图像缓冲区名称错误')
    fd = os.open(directory / name, os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        metadata = os.fstat(fd)
        if (
            not stat.S_ISREG(metadata.st_mode)
            or metadata.st_uid != os.getuid()
            or metadata.st_nlink != 1
            or metadata.st_size != FRAME_BYTES
            or metadata.st_mode & 0o077
        ):
            raise ValueError('图像缓冲区权限、类型或大小错误')
        return mmap.mmap(fd, FRAME_BYTES, access=mmap.ACCESS_WRITE)
    finally:
        os.close(fd)


def read_frame(slot, checksum):
    # The tracker can retain the image for the next exposure. Give it a
    # private copy before acknowledging that the client can use this slot again.
    frame = np.frombuffer(slot, np.uint8).copy().reshape(FRAME)
    if zlib.crc32(frame) != checksum:
        raise ValueError('图像缓冲区校验失败')
    return frame


class Client:
    def __init__(self, address=CHANNEL, timeout=5.0):
        self.sock = Channel(address, timeout=timeout)
        try:
            self.sock.connect()
            self.info = receive(self.sock)
            if self.info.get('transport') != TRANSPORT:
                raise ValueError('本地推理服务版本不匹配')
            self.slot = writable_slot(address, self.info.pop('slot'))
            self.sock.timeout = 1.0
        except BaseException:
            self.sock.disconnect()
            raise

    def predict(self, bgr, index):
        if bgr.shape != FRAME or bgr.dtype != np.uint8:
            raise ValueError('需要 640×480 BGR8 彩色图')
        start = time.perf_counter()
        data = np.ascontiguousarray(bgr)
        checksum = zlib.crc32(data)
        self.slot[:] = memoryview(data).cast('B')
        self.sock.sendall(struct.pack('!II', index, checksum))
        sent = time.perf_counter()
        response = receive(self.sock)
        if response['serial'] != index or response['bgr_crc32'] != checksum:
            raise ValueError('推理帧号或像素校验不匹配')
        response['publish_s'] = sent - start
        response['result_wait_s'] = time.perf_counter() - sent
        return response

    def close(self):
        self.slot.close()
        self.sock.disconnect()


def server_running(address=CHANNEL):
    lock = address / 'server.lock'
    if not lock.exists():
        return False
    with lock.open('a') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


@contextmanager
def worker_session(address=CHANNEL):
    """Start a local CUDA worker only if none is already owned by the user."""
    if server_running(address):
        yield
        return
    target = HOME / 'venv/bin/python'
    if not target.is_file():
        raise RuntimeError('请先按 README 准备 outputs/jasmine/venv')
    env = {
        k: v
        for k, v in os.environ.items()
        if k in ('HOME', 'PATH', 'LANG', 'USER', 'CUDA_VISIBLE_DEVICES', 'LD_LIBRARY_PATH')
    }
    env.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    path = HOME / ('inference_' + str(time.time_ns()) + '.log')
    with path.open('w') as log:
        worker = subprocess.Popen(
            [str(target), '-B', '-u', '-m', __spec__.name, '--channel', str(address)],
            cwd=ROOT,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            end = time.monotonic() + 45.0
            while not server_running(address):
                if worker.poll() is not None or time.monotonic() >= end:
                    raise RuntimeError(f'GPU 推理未就绪，检查 {path}')
                time.sleep(0.1)
            yield
        finally:
            if worker.poll() is None:
                worker.terminate()
            try:
                worker.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                worker.kill()
                worker.wait()


def cuda_wait_mode(torch):
    """Yield the local inference thread while its own CUDA context is waiting."""
    import ctypes

    if not torch.version.cuda:
        return 'unavailable'
    try:
        cuda = ctypes.CDLL('libcudart.so.' + torch.version.cuda.split('.')[0])
        flags = ctypes.c_uint()
        if cuda.cudaGetDeviceFlags(ctypes.byref(flags)) == 0:
            # Retain all context flags other than cudaDeviceScheduleMask.
            if cuda.cudaSetDeviceFlags(ctypes.c_uint((flags.value & ~7) | 4)) == 0:
                return 'blocking'
    except (OSError, AttributeError):
        pass
    return 'default'


def cuda_predictor():
    """Capture only the FP32 detector forward pass for one fixed RGB shape."""
    import torch
    from ultralytics.models.yolo.detect import DetectionPredictor

    class GraphPredictor(DetectionPredictor):
        graph = None

        def inference(self, im, *args, **kwargs):
            if (
                args
                or kwargs
                or self.args.augment
                or self.args.embed
                or self.args.visualize
                or im.dtype != torch.float32
                or not im.is_cuda
                or im.shape[:2] != (1, 3)
            ):
                raise ValueError('CUDA 图只支持单帧固定尺寸 FP32 检测')
            if self.graph is None:
                self.static_input = im.clone()
                stream = torch.cuda.Stream(device=im.device)
                current = torch.cuda.current_stream(im.device)
                stream.wait_stream(current)
                with torch.cuda.stream(stream):
                    for _ in range(3):
                        super().inference(self.static_input)
                current.wait_stream(stream)
                self.graph = torch.cuda.CUDAGraph()
                with torch.cuda.graph(self.graph, stream=stream):
                    # DetectionPredictor NMS consumes only the detection tensor.
                    output = super().inference(self.static_input)
                    self.boxes_fp32 = output[0] if isinstance(output, (tuple, list)) else output
                if (
                    self.boxes_fp32.ndim != 3
                    or self.boxes_fp32.shape[0] != 1
                    or self.boxes_fp32.dtype != torch.float32
                ):
                    raise ValueError('需要单张图的 YOLO26 检测张量')
            if im.shape != self.static_input.shape or im.device != self.static_input.device:
                raise ValueError('CUDA 图帧尺寸或设备发生改变')
            self.static_input.copy_(im)
            self.graph.replay()
            # Postprocessing may modify the result. Never expose captured storage.
            return self.boxes_fp32.clone()

    return GraphPredictor


def concurrent_session(kit, weights, device, cfg, motion):
    """Edge-kit inference with sparse flow overlapped with YOLO on the SAME image.

    sparseOptFlow depends only on image pixels and the preceding frame. Other
    GMC methods may consume detections and must use the sequential reference.
    One session owns one tracker, one PyTorch model and one optical-flow state.
    """
    from types import SimpleNamespace

    import cv2
    import lap  # fail locally if missing, before the optional auto-installer
    from ultralytics import YOLO
    from ultralytics.engine.results import Boxes
    from ultralytics.trackers.bot_sort import BOTSORT
    from ultralytics.trackers.utils.gmc import GMC

    cv2.setNumThreads(1)
    model = YOLO(str(weights))
    predictor = cuda_predictor()
    if model.task != 'detect' or dict(model.names) != dict(enumerate(kit.NAMES)):
        raise ValueError('模型任务或类别顺序不匹配')
    model.model.float()
    options = dict(cfg['detection'])
    threshold = options.pop('extra_class_agnostic_dedup')
    track = dict(cfg['tracker'])
    track.pop('frame_rate')  # same nominal 30 fps as the edge kit
    if track['gmc_method'] != 'sparseOptFlow':
        raise ValueError('并行推理只支持稀疏光流')
    tracker = BOTSORT(SimpleNamespace(**track))
    gmc = GMC(track['gmc_method'])

    class FrameGMC:
        method = track['gmc_method']

        def apply(self, *args, **kwargs):
            return self.matrix.copy()

    tracker.gmc = FrameGMC()

    def flow(image, index):
        cv2.setRNGSeed(index)  # OpenCV RNG state is per thread
        return gmc.apply_sparseoptflow(image)

    def infer(image, index):
        cv2.setRNGSeed(index)
        future = motion.submit(flow, image, index)
        result = model.predict(
            image,
            **options,
            predictor=predictor,
            device=device,
            verbose=False,
            save=False,
            stream=False,
            augment=False,
        )[0]
        raw = [kit.box_record(r[:4], r[4], r[5]) for r in result.boxes.data.cpu().tolist()]
        detections = kit.deduplicate(raw, threshold)
        boxes = np.array(
            [[*d['box_xyxy'], d['confidence'], d['class_id']] for d in detections], np.float32
        ).reshape(-1, 6)
        matrix = future.result()
        if matrix.shape != (2, 3) or not np.isfinite(matrix).all():
            raise ValueError('全局运动补偿矩阵无效')
        tracker.gmc.matrix = matrix
        tracked = tracker.update(Boxes(boxes, image.shape[:2]), image)
        out = []
        for x1, y1, x2, y2, tid, score, cls, _ in tracked:
            h, w = image.shape[:2]
            box = [np.clip(x1, 0, w), np.clip(y1, 0, h), np.clip(x2, 0, w), np.clip(y2, 0, h)]
            if box[2] > box[0] and box[3] > box[1]:
                out.append(dict(**kit.box_record(box, score, cls), track_id=int(tid)))
        return detections, out

    return infer


def serve(address, device, reference=False):
    for key, name in [('YOLO_CONFIG_DIR', 'yolo'), ('MPLCONFIGDIR', 'mpl'), ('XDG_CACHE_HOME', 'cache')]:
        (HOME / name).mkdir(parents=True, exist_ok=True)
        os.environ[key] = str(HOME / name)
    os.environ.update(YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false')
    import torch

    from scripts.tools.jasmine_edge_kit.runtime import run_vision as kit

    weights = kit.KIT / 'models/best.pt'
    kit.check_weight(weights)
    cfg = json.loads((kit.RUNTIME / 'settings.json').read_text())
    if cfg['detection'].get('half') is False:
        cfg['detection'].pop('half')  # Default FP32. Avoid a deprecation warning on every exposure.
    if device != 'cpu' and not torch.cuda.is_available():
        raise RuntimeError('当前环境无 CUDA。仅离线诊断可显式指定 --device cpu')
    import cv2
    import ultralytics

    reference = reference or device == 'cpu'
    wait_mode = 'default' if reference else cuda_wait_mode(torch)
    motion = ThreadPoolExecutor(max_workers=1, thread_name_prefix='sparse_flow')

    def new_session():
        if reference:
            return kit.build_inference(weights, device, cfg)
        return concurrent_session(kit, weights, device, cfg, motion)

    info = dict(
        transport=TRANSPORT,
        execution='edge_kit_serial' if reference else 'parallel_sparse_flow',
        model_version=kit.MODEL_VERSION,
        device=device,
        torch=torch.__version__,
        cuda_graph=not reference,
        cuda_wait=wait_mode,
        ultralytics=ultralytics.__version__,
        opencv=cv2.__version__,
        worker_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        runtime_sha256=hashlib.sha256(Path(kit.__file__).read_bytes()).hexdigest(),
        gpu=torch.cuda.get_device_name(0) if device != 'cpu' else None,
        report_confidence=cfg['report_confidence'],
        settings=cfg,
    )
    infer = new_session()
    for i in range(4):
        infer(np.zeros(FRAME, np.uint8), i)
    if device != 'cpu':
        info['cuda_bytes'] = torch.cuda.memory_allocated()
        if not info['cuda_bytes']:
            raise RuntimeError('权重未加载到 GPU')
    del infer
    # Large Torch and Ultralytics module graphs make a gen-2 sweep visible
    # in a camera deadline. Collect them between tracking sessions instead.
    # Young generations stay enabled throughout. No timestamp is changed.
    gc.set_threshold(*gc.get_threshold()[:2], 1000000)
    gc.collect(2)
    address.mkdir(mode=0o700, exist_ok=True)
    conn = Channel(address, server=True, timeout=90.0)
    print(json.dumps(info, ensure_ascii=False), flush=True)
    while True:
        last = -1
        infer = None
        collection_count = gc.get_stats()[2]['collections']
        peak = 0.0
        try:
            conn.accept()
            # A new session owns its tracker and its precomputed optical flow.
            infer = new_session()
            infer(np.zeros(FRAME, np.uint8), 0)
            with session_frame(address) as (name, slot):
                packet(conn, dict(info, slot=name))
                while True:
                    idx, checksum = struct.unpack('!II', conn.read(8))
                    if not last < idx < 2**31:
                        raise ValueError('重复或乱序帧')
                    last = idx
                    frame = read_frame(slot, checksum)
                    start = time.perf_counter()
                    detections, tracks = infer(frame, idx)
                    duration = time.perf_counter() - start
                    peak = max(peak, duration)
                    packet(
                        conn,
                        dict(
                            serial=idx,
                            bgr_crc32=checksum,
                            detections=detections,
                            tracks=tracks,
                            inference_s=duration,
                        ),
                    )
        except (EOFError, OSError, ValueError) as exc:
            print('session ended', last, type(exc).__name__, str(exc), flush=True)
        finally:
            conn.close()
            del infer
            collections = gc.get_stats()[2]['collections'] - collection_count
            if device != 'cpu':
                torch.cuda.synchronize()
            start = time.perf_counter()
            reclaimed = gc.collect(2)
            print(
                json.dumps(
                    dict(
                        last_frame=last,
                        peak_ms=1000 * peak,
                        full_gc_in_session=collections,
                        collected_between_sessions=reclaimed,
                        full_gc_ms=(time.perf_counter() - start) * 1000,
                    )
                ),
                flush=True,
            )


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description='茉莉花离线推理服务，仅接收本地 BGR 图像')
    ap.add_argument('--device', default='0', choices=('0', 'cpu'))
    ap.add_argument('--channel', type=Path, default=CHANNEL)
    ap.add_argument('--reference', action='store_true', help='使用原版串行 build_inference 逐帧复核')
    args = ap.parse_args()
    serve(args.channel, args.device, args.reference)
