"""Local-only model loading and the two independent colour checks for Steady."""

from pathlib import Path

import numpy as np
import torch
from torchvision.models import ConvNeXt_Tiny_Weights, convnext_tiny

from ..verify import STEADY, sha256

BACKBONE_NAME = "convnext_tiny-983f1562.pth"
BACKBONE_SHA256 = "983f1562536e84ff750a1576fb08e54de751dbf2e17c0d8a4a13704341fdcd3d"


def backbone_path(weights_dir):
    """Prefer an explicit local file, otherwise use an existing Torch Hub cache."""
    local = Path(weights_dir) / BACKBONE_NAME
    cache = Path(torch.hub.get_dir()) / "checkpoints" / BACKBONE_NAME
    path = local if local.is_file() else cache
    if not path.is_file():
        raise FileNotFoundError(f"缺少 ConvNeXt-Tiny 权重，请放到 {local} 或 {cache}")
    if sha256(path) != BACKBONE_SHA256:
        raise ValueError(f"ConvNeXt-Tiny 权重校验失败 {path}")
    return path


def _read(path):
    return torch.load(path, map_location="cpu", weights_only=True)


def load_models(fold, device, weights_dir):
    """Load only the four detectors, two heads and shared extractor used for inference."""
    from ultralytics.nn.tasks import DetectionModel

    backbone = backbone_path(weights_dir)
    folder = Path(weights_dir) / fold
    dtype = torch.float16 if device.type == "cuda" else torch.float32
    detectors = []
    for name in ("small", "veil", "combo", "tri"):
        state = _read(folder / f"{name}.pt")
        model = DetectionModel(
            "yolo26s.yaml", ch=3, nc=3 if name == "tri" else 2, verbose=False
        )
        model.end2end = True
        model.load_state_dict(state.get("network", state), strict=True)
        model.eval().requires_grad_(False).to(device)
        model.fuse(verbose=False)
        model.to(dtype=dtype, memory_format=torch.channels_last)
        detectors.append(model)

    cnn = convnext_tiny(weights=None)
    cnn.load_state_dict(_read(backbone), strict=True)
    cnn.classifier[2] = torch.nn.Identity()
    cnn.eval().requires_grad_(False).to(device=device, memory_format=torch.channels_last)

    # D was re-fitted after review. Both D heads are stored together.
    corrected = _read(folder / "heads.pt") if fold == "D" else None
    heads = []
    for name in ("mix", "shade"):
        data = corrected[name] if corrected is not None else _read(folder / f"{name}.pt")
        head = torch.nn.Linear(len(data["mean"]), 2)
        head.load_state_dict(data["head"], strict=True)
        head.eval().requires_grad_(False).to(device)
        heads.append((data["mean"].to(device), data["sd"].to(device), head))
    return detectors, cnn, heads


class _Trees:
    """Evaluate the exported tree arrays without a scikit-learn runtime."""

    def __init__(self, path):
        with np.load(path, allow_pickle=False) as z:
            self.col, self.cut, self.left, self.right, self.p, self.root = (
                z[k] for k in ("col", "cut", "left", "right", "p", "root")
            )
            self.depth = int(z["depth"])

    def predict(self, features):
        rows = np.arange(len(features))[:, None]
        node = self.root[None, :]
        for _ in range(self.depth):
            node = np.where(
                features[rows, self.col[node]] <= self.cut[node],
                self.left[node],
                self.right[node],
            )
        return self.p[node].mean(axis=1)


class ColourCheck:
    """Review disagreements using local hue and a specialist for shaded centres."""

    def __init__(self, folder):
        self.chroma = _Trees(folder / "chroma.npz")
        self.shade = _Trees(folder / "shade.npz")

    def apply(self, features, pairs):
        # Whole bud, centre, dark and bright halves, peak rim. Each zone has
        # raw and white-normalized channel differences.
        x = np.asarray(features, dtype=np.float32)
        zones = x[:, 90:].reshape(len(x), 8, 6)[:, [0, 1, 2, 3, 5], :]
        gr, gb, green = zones.reshape(len(x), 10, 3).transpose(2, 0, 1)
        norm = np.sqrt(gr**2 + gb**2 + 0.0001)
        hue = self.chroma.predict(
            np.concatenate([gr / norm, gb / norm, green / norm, gr - 0.25 * gb], axis=1)
        )
        raw = np.mean(pairs, axis=1, dtype=np.float64)
        selected = np.flatnonzero(
            (x[:, 28] < 0.70)
            & (x[:, 44] - x[:, 4] >= 0.06)
            & (x[:, 12] < 0.08)
            & (x[:, 89] >= 0.75)
            & (hue > 0.25)
            & (raw < 0.80)
        )
        if len(selected):
            features = np.concatenate([gr / (0.1 + np.abs(gb)), gr, gr + 0.15 * gb], axis=1)
            shade = self.shade.predict(features[selected]).astype(np.float64, copy=False)
            corrected = np.minimum(0.95, 2 * shade - 0.5)
            applied = (shade >= 0.60) & (corrected > raw[selected])
            raw[selected[applied]] = corrected[applied]

        results = []
        for value, score in zip(raw.tolist(), hue.tolist()):
            use = (score >= 0.75 or score <= 0.25) and (
                (score > 0.5) != (value > 0.5) or abs(value - 0.5) < 0.25
            )
            combined = 0.4 * value + 0.6 * score if use else None
            results.append((value, score, combined))
        return results


def prepare_backbone():
    """Download only on explicit request, and never replace a mismatched file."""
    try:
        path = backbone_path(STEADY)
    except FileNotFoundError:
        torch.hub.download_url_to_file(
            ConvNeXt_Tiny_Weights.IMAGENET1K_V1.url,
            str(STEADY / BACKBONE_NAME),
            hash_prefix=BACKBONE_SHA256,
        )
        path = backbone_path(STEADY)
    print(f"ConvNeXt-Tiny SHA-256 校验通过 {path}")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="检查并按需下载 Steady 公共特征模型")
    parser.add_argument("--prepare", action="store_true", required=True)
    parser.parse_args()
    prepare_backbone()
