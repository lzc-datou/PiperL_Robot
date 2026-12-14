"""Verify local checkpoints without importing any inference dependencies."""

import argparse
import hashlib
import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-model", action="store_true", help="require the YOLO checkpoint")
    parser.add_argument("--require-sam2", action="store_true", help="require the SAM2 checkpoint")
    args = parser.parse_args()
    model = json.loads((ROOT / "models/detector.json").read_text(encoding="utf-8"))
    protocol = json.loads((ROOT / "sam2_tracking/historical_protocol.json").read_text(encoding="utf-8"))
    check(ROOT / model["path"], model["sha256"], args.require_model)
    check(ROOT / "models/sam2.1_hiera_tiny.pt", protocol["checkpoint_sha256"], args.require_sam2)


if __name__ == "__main__":
    main()
