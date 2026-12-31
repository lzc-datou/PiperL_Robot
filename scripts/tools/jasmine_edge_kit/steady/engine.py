"""One-frame Steady inference on decoded 1280 × 720 BGR frames."""

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import torch
import yaml

from . import fastcolor
from .fastfuse import fuse
from .geometry import iou
from .weights import ColourCheck, load_models


def unpack(pred, low=0.12):
    """Undo the square padding, suppress duplicates, then fuse the three position models."""
    groups = []
    for detections in pred:
        a = detections[detections[:, 4] >= low].copy()
        a[:, [0, 2]] = (a[:, [0, 2]] * (1280 / 960)).clip(0, 1280)
        a[:, [1, 3]] = ((a[:, [1, 3]] - 210) * (1280 / 960)).clip(0, 720)
        a = a[(a[:, 2] > a[:, 0]) & (a[:, 3] > a[:, 1])]
        a = a[np.argsort(-a[:, 4], kind="stable")]
        overlap = iou(a[:, :4], a[:, :4])
        keep = np.ones(len(a), dtype=bool)
        for j in range(len(a)):
            if keep[j]:
                keep[j + 1 :] &= overlap[j, j + 1 :] <= 0.70
        groups.append(a[keep].tolist())
    # The fourth model contributes maturity evidence and recovery proposals.
    return fuse(groups[:3]), groups[3]


class Engine:
    """Use one instance for one stream. Start over at each video boundary."""

    def __init__(self, fold, device, weights_dir):
        if fold not in ("B", "D"):
            raise ValueError("fold 需要是训练花丛 B 或 D")
        self.device = torch.device(device)
        self.cuda = self.device.type == "cuda"
        if self.device.type not in ("cpu", "cuda"):
            raise ValueError("仅支持 CPU 或 CUDA")
        if self.cuda and not torch.cuda.is_available():
            raise RuntimeError("CUDA 不可用，请指定 cpu 或检查 PyTorch 和显卡驱动")

        os.environ.update(YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false", DO_NOT_TRACK="1")
        import ultralytics

        if ultralytics.__version__ != "8.4.153":
            raise RuntimeError("此版本的模型和跟踪器需要 ultralytics==8.4.153")
        config = Path(ultralytics.__file__).parent / "cfg/trackers/botsort.yaml"
        self.bot = yaml.safe_load(config.read_text(encoding="utf-8"))

        if self.cuda:
            torch.backends.cudnn.deterministic = True
            torch.backends.cudnn.benchmark = False
            torch.backends.cudnn.allow_tf32 = True
            torch.backends.cuda.matmul.allow_tf32 = True
        torch.set_num_threads(2)
        cv2.ocl.setUseOpenCL(False)
        cv2.setNumThreads(4)
        self.loc, self.cnn, self.heads = load_models(fold, self.device, weights_dir)
        self.check = ColourCheck(Path(weights_dir) / fold)
        self.dtype = torch.float16 if self.cuda else torch.float32
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.device)
        self.sd = torch.tensor([0.229, 0.224, 0.225], device=self.device)
        self.axis = torch.arange(224, device=self.device, dtype=torch.float32)
        self.gmc = None
        self.pool = ThreadPoolExecutor(max_workers=1)

    def start(self):
        from ultralytics.trackers.bot_sort import BOTSORT
        from ultralytics.trackers.basetrack import BaseTrack

        self.tracker = BOTSORT(SimpleNamespace(**self.bot))
        BaseTrack._count = 0
        # Estimate camera motion in parallel with detection, once per frame.
        self.gmc = self.tracker.gmc
        self.tracker.gmc = SimpleNamespace(
            method=self.gmc.method, apply=lambda *args: self.transform
        )

    @torch.inference_mode()
    def proposals(self, im):
        if im.shape != (720, 1280, 3) or im.dtype != np.uint8:
            raise ValueError("需要 1280×720 的 uint8 BGR 彩色帧")
        if self.gmc is None:
            raise RuntimeError("请先调用 Engine.start() 重置跟踪状态")
        motion = self.pool.submit(self.gmc.apply_sparseoptflow, im)
        square = np.full((1, 960, 960, 3), 114, dtype=np.uint8)
        square[0, 210:750] = cv2.resize(im, (960, 540), interpolation=cv2.INTER_LINEAR)[
            :, :, ::-1
        ]
        small = torch.from_numpy(square).to(self.device).permute(0, 3, 1, 2)
        small = small.float().div_(255).to(self.dtype)
        native = torch.full((1, 768, 1280, 3), 114, device=self.device, dtype=self.dtype)
        native[0, 24:-24].copy_(torch.from_numpy(im).to(self.device).flip(2))
        native = native.div_(255).permute(0, 3, 1, 2)
        outputs = []
        for j, net in enumerate(self.loc):
            out = net(native if j == 2 else small)
            outputs.append((out[0] if isinstance(out, tuple) else out)[0])
        pred = torch.stack(outputs).float().cpu().numpy()
        # Transform native padded coordinates to the same 960-square grid.
        pred[2, :, [0, 2]] *= 0.75
        pred[2, :, [1, 3]] = (pred[2, :, [1, 3]] - 24) * 0.75 + 210
        if not np.isfinite(pred).all():
            raise ValueError("检测器输出含非有限值")
        return pred, motion

    def associate(self, im, p, motion):
        from ultralytics.engine.results import Boxes

        self.transform = motion.result()
        a = np.asarray(p, dtype=np.float64).reshape(-1, 6)
        indices = np.flatnonzero(a[:, 5] == 0)
        boxes = Boxes(np.ascontiguousarray(a[indices], dtype=np.float32), im.shape[:2])
        ids = [0] * len(p)
        for item in self.tracker.update(boxes, im):
            j = indices[int(item[-1])]
            if ids[j]:
                raise RuntimeError("跟踪器给同一花蕾分配了两个编号")
            ids[j] = int(item[4])
        return ids

    def _encode(self, pixels, boxes):
        # Keep the original GPU batch sizes and fixed-point affine grid. Pixel
        # coordinates replicate OpenCV interpolation with replicated borders.
        count = len(boxes)
        n = next(n for n in (8, 16, 32) if n >= count) if self.cuda else count
        b = torch.ones((n, 4), dtype=torch.float32, device=self.device)
        b[:count] = torch.as_tensor(boxes, dtype=torch.float32, device=self.device)
        size = (torch.maximum(b[:, 2] - b[:, 0], b[:, 3] - b[:, 1]) * 1.2).clamp_min(
            3.0
        ) / 224.0
        center = (b[:, 2:] + b[:, :2]) * 0.5 - 0.5 - 111.5 * size[:, None]
        scaled = torch.round(1024 * size[:, None] * self.axis)
        uv = (
            torch.floor(
                (scaled[:, None, :] + torch.round(center[:, :, None] * 1024) + 16.0) / 32.0
            )
            / 32.0
        )
        u = ((uv[:, 0] + 0.5) * (2 / 1280) - 1)[:, None, :].expand(-1, 224, -1)
        v = ((uv[:, 1] + 0.5) * (2 / 720) - 1)[:, :, None].expand(-1, -1, 224)
        grid = torch.stack((u, v), 3).reshape(1, n * 224, 224, 2)
        x = torch.nn.functional.grid_sample(
            pixels, grid, align_corners=False, padding_mode="border"
        )
        x = x.permute(0, 2, 3, 1).reshape(n, 224, 224, 3).flip([3])
        x = ((x + 0.50001).floor() / 255.0 - self.mean) / self.sd
        x = torch.cat([x, x.flip([2])], 0).permute(0, 3, 1, 2)
        with torch.autocast(
            "cuda", dtype=torch.float16, enabled=self.cuda, cache_enabled=False
        ):
            q = self.cnn(x).float()
        return ((q[:n] + q[n:]) * 0.5)[:count]

    @torch.inference_mode()
    def classify(self, im, boxes):
        """Return maturity, hue and optional colour correction for each bud."""
        if not len(boxes):
            return []
        pixels = torch.from_numpy(im).to(self.device).permute(2, 0, 1).unsqueeze(0).float()
        nets = [self._encode(pixels, boxes[i : i + 32]) for i in range(0, len(boxes), 32)]
        features = fastcolor.extract(im, boxes)
        z = torch.cat((torch.cat(nets), torch.from_numpy(features).to(self.device)), dim=1)
        predictions = []
        for mean, sd, head in self.heads:
            norm = ((z[:, : len(mean)] - mean) / sd).clamp(-5, 5)
            predictions.append(head(norm).softmax(-1)[:, 0])
        return self.check.apply(features, torch.stack(predictions, 1).cpu().numpy())

    def close(self):
        self.pool.shutdown()
