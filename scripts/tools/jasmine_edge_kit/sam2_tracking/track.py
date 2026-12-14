"""Track a first-frame box through a recorded PNG sequence. Write observations to stdout."""

import argparse
from contextlib import nullcontext
import csv
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch
from uuid import uuid4


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def run(args):
    sys.path.insert(0, str(ROOT))
    from verify import sha256
    model = ROOT / "models/sam2.1_hiera_tiny.pt"
    protocol = json.loads((HERE / "historical_protocol.json").read_text(encoding="utf-8"))
    if sha256(model) != protocol["checkpoint_sha256"]:
        raise ValueError("SAM2 checkpoint hash mismatch")
    with args.frames.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    if args.limit is not None:
        rows = rows[:args.limit]
    if not rows:
        raise ValueError("no frames")
    paths = []
    for i, row in enumerate(rows):
        name = row["filename"]
        if Path(name).name != name:
            raise ValueError("expected a PNG filename in frames.csv")
        path = args.frames.parent / "rgb" / name
        row["source_frame"] = int(row["source_frame"])
        row["timestamp_ms"] = float(row["timestamp_ms"])
        if row["source_frame"] < 0 or not math.isfinite(row["timestamp_ms"]) or row["timestamp_ms"] < 0:
            raise ValueError("invalid frame number or timestamp")
        if i and (row["source_frame"] <= rows[i-1]["source_frame"] or
                  row["timestamp_ms"] <= rows[i-1]["timestamp_ms"]):
            raise ValueError("frame numbers and timestamps must increase")
        if sha256(path) != row["sha256"]:
            raise ValueError(f"RGB hash mismatch: {name}")
        paths.append(path)

    import torch
    import cv2
    from PIL import Image
    from project_frames import CausalPNGFrames, component
    sys.path.insert(0, str(HERE / "vendor"))
    from sam2.build_sam import build_sam2_video_predictor
    import sam2.sam2_video_predictor as backend

    with Image.open(paths[0]) as frame:
        width, height = frame.size
    x1, y1, x2, y2 = args.box
    if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
        raise ValueError("first-frame box is outside the RGB image")
    for path in paths[1:]:
        with Image.open(path) as frame:
            if frame.size != (width, height):
                raise ValueError(f"image dimensions changed: {path.name}")
    device = args.device if args.device != "auto" else ("cuda" if torch.cuda.is_available() else "cpu")
    if device == "cuda" and not torch.cuda.is_available():
        raise ValueError("CUDA unavailable")
    torch.set_num_threads(2)
    torch.manual_seed(0)
    torch.backends.cudnn.benchmark = False
    torch.backends.cuda.matmul.allow_tf32 = False
    cv2.setNumThreads(1)
    predictor = build_sam2_video_predictor(protocol["configuration"]["config"], str(model), device=device)
    predictor.fill_hole_area = 0
    run_id = str(uuid4())

    def load_pngs(video_path, image_size, img_mean=(.485, .456, .406), img_std=(.229, .224, .225), **kwargs):
        return CausalPNGFrames(paths, image_size, img_mean, img_std), height, width

    precision = (torch.autocast("cuda", dtype=torch.bfloat16)
                 if device == "cuda" and torch.cuda.is_bf16_supported() else nullcontext())
    with torch.inference_mode(), precision, patch.object(backend, "load_video_frames", load_pngs):
        state = predictor.init_state(str(args.frames), offload_video_to_cpu=True, offload_state_to_cpu=True)
        predictor.add_new_points_or_box(state, frame_idx=0, obj_id=1, box=args.box)
        for i, ids, logits in predictor.propagate_in_video(state, reverse=False):
            if list(ids) != [1]:
                raise RuntimeError("unexpected target ID")
            row = rows[i]
            box = args.box if i == 0 else component((logits[0, 0] > 0).cpu().numpy())[0]
            status = "tracked" if box is not None else "lost"
            target = dict(track_id=1, status=status, class_id=None, class_name=None,
                          box_xyxy=box, confidence=None)
            if box is not None:
                target["confidence_source"] = "not_provided_by_sam2_mask"
            record = dict(run_id=run_id, frame_index=i, source_frame=row["source_frame"], timestamp_ms=row["timestamp_ms"],
                          timestamp_source="recorded_capture_ms", camera_id=args.camera_id, frame_id="unconfigured",
                          image_size=[width, height], coordinate_frame="image_pixels", source=row["filename"],
                          model_version="sam2.1_hiera_tiny_" + protocol["checkpoint_sha256"] + "_L5",
                          measurement_source="manual_first_box" if i == 0 else "sam2_cleaned_mask",
                          target=target, detections=[], point_camera_m=None, point_base_m=None)
            print(json.dumps(record, allow_nan=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", required=True, type=Path, help="frames.csv next to rgb/")
    parser.add_argument("--box", required=True, type=float, nargs=4, metavar=("X1","Y1","X2","Y2"))
    parser.add_argument("--camera-id", required=True, help="camera identifier associated with this recording")
    parser.add_argument("--device", choices=("auto", "cpu", "cuda"), default="auto")
    parser.add_argument("--limit", type=int, help="optional number of frames to process")
    args = parser.parse_args()
    if args.limit is not None and args.limit < 1:
        parser.error("--limit must be positive")
    try:
        run(args)
    except (OSError, ImportError, KeyError, ValueError) as exc:
        sys.exit(f"SAM2 replay: {exc}")
