"""Detect jasmine flowers and track the first selected target with BoT-SORT."""
import argparse
from contextlib import closing
import csv
import hashlib
import json
import math
import os
import re
import sys
import time
import uuid
from itertools import chain, islice
from pathlib import Path
from types import SimpleNamespace

RUNTIME = Path(__file__).resolve().parent
KIT = RUNTIME.parent
WEIGHT_SHA = "6ab85506f27dc59fc6c300cc1a384c2704e046fa7786d994519d2c2424efe7e0"
MODEL_VERSION = "YOLO26s-detect_s960@sha256:" + WEIGHT_SHA
NAMES = ("bud_mature", "bud_immature", "flower_opened")
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def check_weight(path):
    if not path.is_file():
        raise ValueError(f"缺少茉莉花专用检测权重 {path}。请从原训练 runs/detect_s960/weights/best.pt 恢复。预期 SHA-256 {WEIGHT_SHA}")
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != WEIGHT_SHA:
        raise ValueError(f"权重校验失败，收到 {digest.hexdigest()}，预期 {WEIGHT_SHA}。")


def ious(box, others):
    import numpy as np
    boxes = np.asarray(others, dtype=float).reshape(-1, 4)
    box = np.asarray(box, dtype=float)
    intersection = np.maximum(0, np.minimum(box[2:], boxes[:, 2:]) - np.maximum(box[:2], boxes[:, :2])).prod(1)
    return intersection / np.maximum((box[2:] - box[:2]).prod() + (boxes[:, 2:] - boxes[:, :2]).prod(1) - intersection, 1e-12)


def deduplicate(detections, threshold):
    # scripts/run_round5_detection_dedup.py: descending confidence, stable ties,
    # suppress strictly above threshold, then restore original detection order.
    order = sorted(range(len(detections)), key=lambda i: (-detections[i]["confidence"], i))
    keep = []
    while order:
        current, order = order[0], order[1:]
        keep.append(current)
        if order:
            overlaps = ious(detections[current]["box_xyxy"], [detections[i]["box_xyxy"] for i in order])
            order = [i for i, overlap in zip(order, overlaps) if overlap <= threshold]
    return [detections[i] for i in sorted(keep)]


def select_first(tracks, point, box, report_confidence):
    if point is not None:
        x, y = point
        matches = [t for t in tracks if t["box_xyxy"][0] <= x < t["box_xyxy"][2]
                   and t["box_xyxy"][1] <= y < t["box_xyxy"][3]]
    elif box is not None:
        overlaps = ious(box, [t["box_xyxy"] for t in tracks])
        matches = [t for t, overlap in zip(tracks, overlaps) if overlap >= 0.5]
    else:
        mature = [t for t in tracks if t["class_id"] == 0 and t["confidence"] >= report_confidence]
        return max(mature, key=lambda t: (t["confidence"], -t["track_id"]), default=None)
    return matches[0] if len(matches) == 1 else None


def box_record(box, score, cls):
    if not float(cls).is_integer() or not 0 <= cls < len(NAMES) or not 0 <= score <= 1:
        raise ValueError("检测输出的类别或置信度异常")
    if not all(math.isfinite(v) for v in box) or box[2] <= box[0] or box[3] <= box[1]:
        raise ValueError("检测或跟踪输出的坐标无效")
    return {"box_xyxy": [float(v) for v in box], "class_id": int(cls), "class_name": NAMES[int(cls)], "confidence": float(score)}


def target_observation(track_id, row):
    fields = {"box_xyxy": None, "class_id": None, "class_name": None, "confidence": None}
    if row is None:
        return {**fields, "track_id": track_id, "status": "lost" if track_id is not None else "uninitialized"}
    return {**row, "status": "tracked"}


def directory_frames(directory):
    import cv2
    manifest = directory.parent / "frames.csv"
    files = [p for p in directory.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES]
    if not files:
        raise ValueError(f"图像目录为空 {directory}")
    if manifest.is_file():
        with manifest.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream)
            required = {"filename", "timestamp_ms", "source_frame"}
            if not required.issubset(reader.fieldnames or []):
                raise ValueError(f"{manifest} 缺少字段 {sorted(required)}")
            rows = list(reader)
        if len(rows) != len(files) or {r["filename"] for r in rows} != {p.name for p in files}:
            raise ValueError("frames.csv 与图像目录中的文件无法一一对应")
    else:
        def natural_key(p):
            return [int(v) if i % 2 else v.casefold() for i, v in enumerate(re.split(r"(\d+)", p.name))]
        rows = [{"filename": p.name} for p in sorted(files, key=natural_key)]
    previous_time, previous_frame = -math.inf, -1
    for row in rows:
        path = directory / row["filename"]
        stamp, source_frame, clock = None, None, "unavailable"
        if manifest.is_file():
            stamp, source_frame = float(row["timestamp_ms"]), int(row["source_frame"])
            if not math.isfinite(stamp) or stamp <= previous_time or source_frame <= previous_frame:
                raise ValueError("frames.csv 时间戳及源帧序号必须递增")
            previous_time, previous_frame = stamp, source_frame
            clock = "recorded_capture_ms"
            if row.get("sha256") and hashlib.sha256(path.read_bytes()).hexdigest() != row["sha256"]:
                raise ValueError(f"样例图像校验失败 {path}")
        # OpenCV on Windows can fail to open paths containing non-ASCII text.
        if os.name == "nt":
            import numpy as np
            data = np.frombuffer(path.read_bytes(), dtype=np.uint8)
            img = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        else:
            img = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError(f"不能解码图像 {path}")
        yield img, path.name, source_frame, stamp, clock


def capture_frames(source, camera, camera_size=None):
    import cv2
    cap = cv2.VideoCapture(camera if camera is not None else str(source))
    previous_time = -math.inf
    try:
        if not cap.isOpened():
            raise ValueError(f"无法打开输入 {camera if camera is not None else source}")
        if camera is not None and camera_size:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera_size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera_size[1])
        index = 0
        while True:
            ok, img = cap.read()
            if not ok:
                if camera is not None or index == 0:
                    raise ValueError(f"读取输入第 {index} 帧失败")
                break
            if camera is not None:
                stamp, clock, name = time.time_ns() / 1e6, "host_received_unix_ms", f"camera:{camera}"
            else:
                name = source.name
                stamp = cap.get(cv2.CAP_PROP_POS_MSEC)
                if math.isfinite(stamp) and stamp >= 0 and stamp > previous_time:
                    previous_time, clock = stamp, "video_position_ms"
                else:
                    stamp, clock = None, "unavailable"
            yield img, name, index, stamp, clock
            index += 1
    finally:
        cap.release()


def steady_detections(result):
    """Map the Steady pick to the filtered rows, keeping the original IDs."""
    rows, pick = [], None
    for i in result["reported"]:
        box = result["p"][i]
        item = box_record(box[:4], box[4], result["cls"][i])
        item["track_id"] = result["ids"][i] or None
        item["maturity_score"] = result["sm"][i]
        if i == result["pick"]:
            pick = len(rows)
        rows.append(item)
    return rows, pick


def rows_for_frames(frames, infer, settings, args, *, steady_version=None):
    selected_id = None
    shape = None
    run_id = str(uuid.uuid4())
    # Steady already filters reports using confidence, identity and context.
    threshold = 0.0 if steady_version else settings["report_confidence"]
    auto = "first_steady_pick" if steady_version else "highest_confidence_mature"
    selection = "point" if args.point else "box" if args.box else auto
    for index, (image, source, source_frame, stamp, clock) in enumerate(frames):
        height, width = image.shape[:2]
        if index == 0:
            shape = (height, width)
            if args.point and not (0 <= args.point[0] < width and 0 <= args.point[1] < height):
                raise ValueError("首帧选择点超出图像范围")
            if args.box and not (0 <= args.box[0] < args.box[2] <= width and 0 <= args.box[1] < args.box[3] <= height):
                raise ValueError("首帧选择框无效或超出图像范围")
        if (height, width) != shape:
            raise ValueError("输入尺寸在跟踪途中发生变化，请重新初始化")
        extra = {}
        if steady_version:
            result = infer(image, index)
            detections, pick = steady_detections(result)
            tracks = [d for d in detections if d["track_id"] is not None]
            candidates = sum(b[5] == 0 for b in result["p"])
            extra["frame_pick_index"] = pick
        else:
            detections, tracks = infer(image, index)
            candidates = len(detections)
            detections = [d for d in detections if d["confidence"] >= threshold]
        if index == 0:
            if steady_version and not (args.point or args.box):
                selected = detections[pick] if pick is not None else None
            else:
                selected = select_first(tracks, args.point, args.box, threshold)
            selected_id = selected["track_id"] if selected else None
            if selected_id is None:
                selected = None
        else:
            selected = next((t for t in tracks if t["track_id"] == selected_id), None)
        yield {"schema_version": 1, "run_id": run_id, "model_version": steady_version or MODEL_VERSION,
               "source": source, "source_frame": source_frame, "frame_index": index,
               "frame_id": args.frame_id, "camera_id": args.camera_id, "image_size": [width, height],
               "timestamp_ms": stamp, "timestamp_source": clock, "coordinate_frame": "image_pixels",
               "detections": detections, "tracker_candidate_count": candidates, "selection": selection, **extra,
               "target": target_observation(selected_id, selected), "point_camera_m": None, "point_base_m": None}


def build_inference(weights, device, settings):
    # Only the explicitly hash-verified local checkpoint is admitted.
    os.environ["YOLO_AUTOINSTALL"] = "false"
    os.environ["YOLO_OFFLINE"] = "true"
    import cv2
    import lap  # Fail before Ultralytics' optional dependency auto-installer.
    import numpy as np
    from ultralytics import YOLO
    from ultralytics.engine.results import Boxes
    from ultralytics.trackers.bot_sort import BOTSORT
    from ultralytics.trackers.utils.gmc import GMC

    model = YOLO(str(weights))
    if model.task != "detect" or dict(model.names) != dict(enumerate(NAMES)):
        raise ValueError(f"模型任务或类别顺序不匹配 {model.task}, {model.names}")
    model.model.float()
    tracker_config = dict(settings["tracker"])
    tracker_config.pop("frame_rate")  # As in historical T1; the tracker uses its nominal 30 fps.
    tracker = BOTSORT(SimpleNamespace(**tracker_config))
    # Historical T1 precomputes sparse optical flow once per input frame, even
    # when there are no boxes, and passes this matrix into the tracker.
    gmc = GMC(tracker_config["gmc_method"])

    class FrameGMC:
        method = tracker_config["gmc_method"]

        def apply(self, *args, **kwargs):
            return self.matrix.copy()

    tracker.gmc = FrameGMC()
    detector_config = dict(settings["detection"])
    threshold = detector_config.pop("extra_class_agnostic_dedup")
    cv2.setNumThreads(1)

    def infer(image, frame_index):
        cv2.setRNGSeed(frame_index)
        result = model.predict(image, **detector_config, device=device, verbose=False,
                               save=False, stream=False, augment=False)[0]
        rows = [box_record(row[:4], row[4], row[5]) for row in result.boxes.data.cpu().tolist()]
        detections = deduplicate(rows, threshold)
        arr = np.array([[*d["box_xyxy"], d["confidence"], d["class_id"]] for d in detections], np.float32).reshape(-1, 6)
        high = arr[arr[:, 4] >= tracker_config["track_high_thresh"], :4]
        tracker.gmc.matrix = gmc.apply(image, high)
        if tracker.gmc.matrix.shape != (2, 3) or not np.isfinite(tracker.gmc.matrix).all():
            raise ValueError("全局运动补偿矩阵无效")
        tracked = tracker.update(Boxes(arr, image.shape[:2]), image)
        tracks = []
        for x1, y1, x2, y2, tid, score, cls, _ in tracked:
            # Kalman estimates at image borders may extend outside the source.
            h, w = image.shape[:2]
            box = [np.clip(x1, 0, w), np.clip(y1, 0, h), np.clip(x2, 0, w), np.clip(y2, 0, h)]
            if box[2] > box[0] and box[3] > box[1]:
                tracks.append({**box_record(box, score, cls), "track_id": int(tid)})
        return detections, tracks
    return infer


def run_inference(frames, args):
    if not args.steady:
        weights = args.weights or KIT / "models/best.pt"
        check_weight(weights)
        settings = json.loads((RUNTIME / "settings.json").read_text(encoding="utf-8"))
        infer = build_inference(weights.resolve(), args.device, settings)
        yield from rows_for_frames(frames, infer, settings, args)
        return

    # Allow the existing direct script command as well as python -m.
    root = str(KIT.parents[2])
    if root not in sys.path:
        sys.path.insert(0, root)
    from scripts.tools.jasmine_edge_kit.verify import STEADY, verify_steady

    version = verify_steady(args.steady)
    cache = Path(root) / "outputs/jasmine_steady"
    # Ultralytics tests the parent before creating its own subdirectory.
    if "YOLO_CONFIG_DIR" not in os.environ:
        cache.mkdir(parents=True, exist_ok=True)
        os.environ["YOLO_CONFIG_DIR"] = str(cache)
    os.environ.setdefault("MPLCONFIGDIR", str(cache / "mpl"))
    from scripts.tools.jasmine_edge_kit.steady.engine import Engine
    from scripts.tools.jasmine_edge_kit.steady.pipeline import Steady

    device = "cuda:" + args.device if args.device.isdecimal() else args.device
    with closing(Engine(args.steady, device, STEADY)) as engine:
        pipeline = Steady(engine)
        model = f"{version}/{args.steady}/{'fp16' if engine.cuda else 'fp32'}"
        yield from rows_for_frames(frames, lambda im, i: pipeline.step(i, im),
                                   None, args, steady_version=model)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    inputs = p.add_mutually_exclusive_group()
    inputs.add_argument("--source", type=Path, help="图像目录或本地视频；默认 samples/bag_028/rgb")
    inputs.add_argument("--camera", type=int, help="OpenCV 相机编号")
    model = p.add_mutually_exclusive_group()
    model.add_argument("--weights", type=Path, help="原单模型权重，默认 models/best.pt")
    model.add_argument("--steady", choices=("B", "D"), help="使用指定组的 Steady 多模型，输入须为 1280×720")
    p.add_argument("--device", default="cpu", help="PyTorch 设备，例如 cpu 或 0（首张 CUDA 卡）")
    p.add_argument("--output", type=Path, required=True, help="写入新的 JSONL 文件")
    p.add_argument("--camera-id", default="unconfigured")
    p.add_argument("--frame-id", default="unconfigured", help="逻辑相机光学坐标系名称")
    selection = p.add_mutually_exclusive_group()
    selection.add_argument("--point", nargs=2, type=float, metavar=("X", "Y"))
    selection.add_argument("--box", nargs=4, type=float, metavar=("X1", "Y1", "X2", "Y2"))
    p.add_argument("--max-frames", type=int, help="最多处理的帧数")
    args = p.parse_args()
    source = args.source or KIT / "samples/bag_028/rgb"
    try:
        if args.max_frames is not None and args.max_frames < 1:
            raise ValueError("--max-frames 必须为正数")
        if args.camera is not None and args.camera < 0:
            raise ValueError("--camera 必须为非负整数")
        if not args.camera_id.strip() or not args.frame_id.strip():
            raise ValueError("相机和坐标系名称不能为空")
        if args.output.exists():
            raise ValueError(f"请指定新的输出文件，已有文件 {args.output}")
        if args.camera is None and not (source.is_file() or source.is_dir()):
            raise ValueError(f"找不到图像目录或视频 {source}")
        if args.camera is None and source.is_dir():
            frames = directory_frames(source)
        else:
            frames = capture_frames(source, args.camera, (1280, 720) if args.steady else None)
        with closing(frames), closing(run_inference(islice(frames, args.max_frames), args)) as rows:
            first = next(rows, None)
            if first is None:
                raise ValueError("输入中没有可解码的帧")
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", encoding="utf-8") as stream:
                for row in chain((first,), rows):
                    stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
                    stream.flush()
    except (ValueError, OSError, ImportError, RuntimeError, KeyError) as exc:
        p.exit(2, f"视觉入口停止：{exc}\n")
    except KeyboardInterrupt:
        p.exit(130, "采集已停止，已完成的帧保留在输出文件中。\n")


if __name__ == "__main__":
    main()
