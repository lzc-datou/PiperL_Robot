"""Verify local checkpoints without importing any inference dependencies."""

import argparse
import hashlib
import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
STEADY = ROOT / "models/steady"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def check(path, expected, required):
    name = path.relative_to(ROOT)
    if not path.is_file():
        if required:
            sys.exit(f"缺少权重 {name}，请参阅 README.md。")
        print(f"未安装可选权重 {name}")
    elif sha256(path) != expected:
        sys.exit(f"{name} SHA-256 校验失败，预期 {expected}")
    else:
        print(f"{name} SHA-256 校验通过")


def verify_steady(fold, root=STEADY):
    """Require every project checkpoint used by the requested training fold."""
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    expected = manifest["folds"][fold]["weights"]
    names = {"small.pt", "veil.pt", "combo.pt", "tri.pt", "chroma.npz", "shade.npz"}
    names.update({"mix.pt", "shade.pt"} if fold == "B" else {"heads.pt"})
    if set(expected) != names:
        raise ValueError(f"Steady {fold} 权重清单与推理入口不符")
    for name, digest in expected.items():
        path = root / fold / name
        if not path.is_file() or sha256(path) != digest:
            raise ValueError(f"Steady {fold} 权重缺失或校验失败 {path}，预期 SHA-256 {digest}")
    return manifest["version"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-model", action="store_true", help="require the YOLO checkpoint")
    parser.add_argument("--require-sam2", action="store_true", help="require the SAM2 checkpoint")
    parser.add_argument("--require-steady", action="store_true", help="check both Steady folds")
    args = parser.parse_args()
    if args.require_steady:
        try:
            for fold in ("B", "D"):
                print(f"{verify_steady(fold)} / {fold} 专用权重 SHA-256 校验通过")
        except (KeyError, ValueError, OSError) as exc:
            parser.error(str(exc))
    model = json.loads((ROOT / "models/detector.json").read_text(encoding="utf-8"))
    protocol = json.loads((ROOT / "sam2_tracking/historical_protocol.json").read_text(encoding="utf-8"))
    check(ROOT / model["path"], model["sha256"], args.require_model)
    check(ROOT / "models/sam2.1_hiera_tiny.pt", protocol["checkpoint_sha256"], args.require_sam2)


if __name__ == "__main__":
    main()
