"""Extract 90 colour and 48 shade features from 32 × 32 pixel patches."""

import ctypes as C
import cv2
import numpy as np

from .build import library_path


try:
    lib = C.CDLL(str(library_path("fastcolor")))
except OSError as exc:
    raise ImportError(
        "请先执行 python scripts/tools/jasmine_edge_kit/steady/build.py 构建本机推理库。"
    ) from exc

native = lib.steady_colour
native.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p, C.c_int]
native.restype = None


def neutral(im):
    """Matches the original brightest-decile estimator via exact integer channel sums."""
    a = cv2.resize(im, (160, 90), interpolation=cv2.INTER_AREA).reshape(-1, 3)
    l = a[:, 0].astype(np.int16) + a[:, 1] + a[:, 2]
    # A linear 90th percentile over 14400 samples is between items 12959
    # and 12960. Integer ties include all pixels tied with item 12960.
    t = np.partition(l, 12960)[12960]
    return np.maximum(25.0, a[l >= t].mean(0, dtype=np.float32)[::-1])


def extract(im, boxes):
    n = len(boxes)
    y = np.empty((n, 138), np.float32)
    if not n:
        return y
    if im.dtype != np.uint8 or im.ndim != 3 or im.shape[-1] != 3:
        raise ValueError("uint8 HWC BGR required")
    white = np.ascontiguousarray(neutral(im), dtype=np.float32)
    if white.shape != (3,) or not np.isfinite(white).all() or white.min() <= 0:
        raise ValueError("Invalid white reference")
    roi = np.empty((n, 32, 32, 3), np.uint8)
    b = np.asarray(boxes, dtype=np.float64)
    if b.ndim != 2 or b.shape[1] < 4 or not np.isfinite(b[:, :4]).all():
        raise ValueError("Invalid boxes")
    sx = (b[:, 2] - b[:, 0]) / 32
    sy = (b[:, 3] - b[:, 1]) / 32
    mat = np.zeros((n, 2, 3), np.float32)
    mat[:, 0, 0] = sx
    mat[:, 1, 1] = sy
    mat[:, 0, 2] = b[:, 0] + 0.5 * sx - 0.5
    mat[:, 1, 2] = b[:, 1] + 0.5 * sy - 0.5
    for m, r in zip(mat, roi):
        cv2.warpAffine(
            im,
            m,
            (32, 32),
            dst=r,
            flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        )
    native(roi.ctypes.data, white.ctypes.data, y.ctypes.data, n)
    return y
