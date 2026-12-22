"""Device-free replay, observation-only RGB capture and optional tracking samples."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from datetime import datetime
import os
import signal
import subprocess
import json
from pathlib import Path
import shutil
import time

import cv2
import numpy as np

from scripts.task.common.aruco import Camera

ROOT = Path(__file__).resolve().parents[3]/'outputs/tasks/visual_servo/pnp_capture'
STAGES = ('固定正视', '固定倾斜', '左右平移', '靠近再远离', '重复容易丢码的动作')


class TrackingSamples:
    """Sample the actual PnP input after publication. Never block waiting for disk."""
    def __init__(self, directory):
        self.path = Path(directory)/'pnp_samples'
        self.path.mkdir(exist_ok=False)
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='pnp-samples')
        self.pending = []
        self.next_burst = self.remaining = self.next_idle = 0
        self.counts = Counter()
        self.dropped = 0
        self.error = None

    def add(self, stamp, header_ns, gray, camera, metadata, locked, diagnostic):
        if self.error:
            return
        while self.pending and self.pending[0].done():
            job = self.pending.pop(0)
            if job.exception():
                self.error = str(job.exception())
                return
        if locked is None:
            if stamp < self.next_idle or self.counts['idle'] >= 10:
                return
            self.next_idle = stamp+5_000_000_000
            kind = 'idle'
        else:
            if stamp >= self.next_burst:
                self.next_burst, self.remaining = stamp+5_000_000_000, 10
            if self.remaining and self.counts['burst'] < 230:
                self.remaining -= 1
                kind = 'burst'
            elif (diagnostic.get('reason') != 'ok' or locked not in diagnostic.get('ids', ())) and self.counts['failure'] < 60:
                kind = 'failure'
            else:
                return
        if len(self.pending) >= 8:
            self.dropped += 1
            return
        row = dict(file=f'{stamp}.png', stamp_ns=stamp, header_ns=header_ns, kind=kind,
                   locked=locked, reason=diagnostic.get('reason'), ids=diagnostic.get('ids', []),
                   width=camera.width, height=camera.height, k=camera.matrix.tolist(),
                   d=camera.distortion.tolist(), metadata=metadata)
        self.pending.append(self.writer.submit(self._write, row, gray.copy()))
        self.counts[kind] += 1

    def _write(self, row, gray):
        if shutil.disk_usage(self.path).free < 2*1024**3:
            raise OSError('剩余空间不足 2 GiB')
        line = json.dumps(row, allow_nan=False, ensure_ascii=False)
        ok, data = cv2.imencode('.png', gray, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise OSError('PNG 编码失败')
        with (self.path/row['file']).open('xb') as output:
            output.write(data)
        with (self.path/'frames.jsonl').open('a') as index:
            index.write(line+'\n')

    def close(self):
        self.writer.shutdown()
        for job in self.pending:
            if job.exception():
                self.error = str(job.exception())
        print(f'PnP 图片采样 {self.path}，入队 {sum(self.counts.values())}，'
              f'队列满丢弃 {self.dropped}，写入错误 {self.error or "无"}', flush=True)


class Recorder:
    """No frame filtering by detection status. Bound RAM and reserve disk space."""
    def __init__(self, root=ROOT):
        self.path = root/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.path.mkdir(parents=True, exist_ok=False)
        self.ready = False
        self.started = None
        self.last_rx = time.monotonic()
        self.stage = -1
        self.count = self.dropped = self.last = 0
        self.pending = []
        self.writer = ThreadPoolExecutor(max_workers=1)
        self.index = (self.path/'frames.jsonl').open('x')
        print('PNP_CAPTURE='+str(self.path), '等待同步彩色帧', flush=True)

    def done(self):
        now = time.monotonic()
        if now-self.last_rx > (25 if self.started is None else 10):
            raise RuntimeError('未收到同步彩色帧，请检查 camera-pnp、元数据和 ROS 域')
        return self.started is not None and now-self.started >= 4*len(STAGES)

    def add(self, stamp, ros_ns, rgb, camera, metadata):
        now = time.monotonic()
        if self.started is None:
            self.started = now
            print(f'实际彩色流 {camera.width}×{camera.height}', flush=True)
        if rgb.shape != (camera.height, camera.width, 3) or rgb.dtype != np.uint8:
            raise ValueError('彩色数据与内参不匹配')
        self.last_rx = now
        stage = int((now-self.started)/4)
        if stage >= len(STAGES):
            return
        if stage != self.stage:
            self.stage = stage
            print(f'{4*stage:02d}–{4*stage+4:02d} 秒，{STAGES[stage]}', flush=True)
        while self.pending and self.pending[0].done():
            self.pending.pop(0).result()
        if len(self.pending) >= 12 or stamp <= self.last:
            self.dropped += 1
            return
        if self.count % 15 == 0 and shutil.disk_usage(self.path).free < 2*1024**3:
            raise RuntimeError('剩余空间不足 2 GiB，停止采集')
        self.last = stamp
        row = dict(index=self.count, stamp_ns=stamp, header_ns=ros_ns, stage=stage,
                   width=camera.width, height=camera.height, k=camera.matrix.tolist(),
                   d=camera.distortion.tolist(), metadata=metadata)
        self.pending.append(self.writer.submit(self.write, row, rgb.copy()))
        self.count += 1

    def write(self, row, rgb):
        with (self.path/f"{row['index']:06d}.npy").open('xb') as file:
            np.save(file, rgb, allow_pickle=False)
        self.index.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
        self.index.flush()

    def close(self):
        self.writer.shutdown()
        self.index.close()
        for job in self.pending:
            job.result()
        print(f'保存 {self.count} 帧，写队列或乱序丢弃 {self.dropped} 帧，目录 {self.path}', flush=True)


@contextmanager
def camera_session(node, start, short=False):
    """The optional camera launch has a private process group, no robot launch."""
    recorder = node.recorder
    if not start:
        recorder.ready = True
        yield None
        return
    import rclpy
    deadline = time.monotonic()+1.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if node.count_publishers(node.raw_topic):
            raise RuntimeError('已有相机，请用 capture-pnp 直接采集，或先退出旧相机')
    with (recorder.path/'camera.log').open('x') as log:
        profile = 'camera_pnp_short.yaml' if short else 'camera_pnp.yaml'
        command = ['bash', 'scripts/tools/handeye_calibration/session.sh', 'camera', '--color-only',
                   '--camera-options', 'scripts/task/visual_servo/config/'+profile]
        proc = subprocess.Popen(command, cwd=Path(__file__).resolve().parents[3], start_new_session=True,
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            recorder.last_rx = time.monotonic()
            recorder.ready = True
            yield proc
        finally:
            for sig, timeout in [(signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
                if proc.poll() is not None:
                    break
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=timeout)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue


def frames(path):
    camera = key = None
    with (path/'frames.jsonl').open() as index:
        for i, line in enumerate(index):
            row = json.loads(line)
            if row['index'] != i:
                raise ValueError('采集索引不连续')
            new = row['width'], row['height'], row['k'], row['d']
            if new != key:
                camera = Camera(*new[:2], np.array(row['k'], float), np.array(row['d'], float))
                key = new
            image = np.load(path/f'{i:06d}.npy', allow_pickle=False)
            if image.shape != (camera.height, camera.width, 3) or image.dtype != np.uint8:
                raise ValueError(f'第 {i} 帧与内参不匹配')
            yield row, camera, cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)


def metrics(rows, static):
    valid = [r for r in rows if r['reason'] == 'ok']
    times = np.array([r['stamp_ns'] for r in rows], dtype=np.int64)
    # Include leading and trailing invalid intervals, even if no frame passed.
    accepted = [times[0], *(r['stamp_ns'] for r in valid), times[-1]]
    result = dict(frames=len(rows), valid=len(valid), valid_fraction=len(valid)/len(rows),
                  causes=Counter(r['reason'] for r in rows),
                  flow_decode=sum(r['search'] == 'flow_decode' for r in rows),
                  subpixel=sum(r.get('corners') == 'subpixel' for r in valid),
                  max_interval_ms=float(np.diff(accepted).max()/1e6),
                  detection_p95_ms=float(np.percentile([r['ms'] for r in rows], 95)))
    for key in ('actual_exposure', 'gain_level', 'gain'):
        values = [float(r[key]) for r in rows if r.get(key) is not None]
        if values:
            result[key+'_p50_p95'] = np.percentile(values, [50, 95]).tolist()
    if static and len(valid) > 1:
        points = np.array([r['workpoint_mm'] for r in valid])
        result['workpoint_rms_mm'] = float(np.linalg.norm(points.std(axis=0)))
    return result


def compare(source, output, target_id=300):
    from .aruco import SquareDetector, aruco_settings
    from .geometry import settings
    cfg = settings(Path(__file__).with_name('config')/'pnp_real.yaml')
    methods = {name: SquareDetector(aruco_settings(cfg), fit_edges=True, pnp_solver=cfg['pnp_solver'],
                                    frontend=name)
               for name in ('legacy', 'native', 'subpixel', 'temporal', 'full')}
    rows = {name: [] for name in methods}
    output.mkdir(parents=True, exist_ok=False)
    with (output/'diagnostics.jsonl').open('x') as log:
        for row, camera, gray in source:
            for name, detector in methods.items():
                start = time.perf_counter_ns()
                hits, valid = detector.detect(gray, camera, row['stamp_ns']*1e-9)
                record = dict(detector.diagnostics, ms=(time.perf_counter_ns()-start)/1e6,
                              ids=[k for k, _ in hits], index=row['index'], stage=row['stage'],
                              stamp_ns=row['stamp_ns'], width=camera.width, height=camera.height)
                for key in ('actual_exposure', 'gain_level', 'gain', 'frame_number'):
                    record[key] = row['metadata'].get(key)
                if target_id in valid:
                    b = valid[target_id][0]
                    record.update(center_m=b.center.tolist(), normal=b.normal.tolist(),
                                  workpoint_mm=((b.center+cfg['distance_m']*b.normal)*1000).tolist())
                    if 'truth_mm' in row:
                        record['error_mm'] = float(np.linalg.norm(row['truth_mm']-np.array(record['workpoint_mm'])))
                elif valid:
                    record['reason'] = 'wrong_id'
                rows[name].append(record)
                log.write(json.dumps(dict(record, method=name), ensure_ascii=False, allow_nan=False)+'\n')
    if not rows['full']:
        raise ValueError('没有可回放帧')
    summary = {}
    for name, data in rows.items():
        result = metrics(data, False)
        result['stages'] = {str(i): metrics([r for r in data if r['stage'] == i], i < 2)
                            for i in sorted({r['stage'] for r in data})}
        errors = [r['error_mm'] for r in data if 'error_mm' in r]
        if errors:
            result['error_mm_p50_p95_max'] = np.percentile(errors, [50, 95, 100]).tolist()
        summary[name] = result
    (output/'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False))
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--id', type=int, default=300)
    args = parser.parse_args()
    cv2.setNumThreads(3)
    directory = ROOT.parent/'pnp_replay'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    print(directory, flush=True)
    results = compare(frames(args.session), directory, args.id)
    (directory/'source.json').write_text(json.dumps(dict(session=str(args.session.resolve()), target_id=args.id)))
    for name, result in results.items():
        print(name, result['valid'], '/', result['frames'], result['causes'])
