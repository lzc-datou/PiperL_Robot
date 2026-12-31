"""Fuse detections with at most one vote per source model and cluster."""

from itertools import chain
import ctypes as C
import numpy as np

from .build import library_path


try:
    lib = C.CDLL(str(library_path("fastfuse")))
except OSError as exc:
    raise ImportError(
        "请先执行 python scripts/tools/jasmine_edge_kit/steady/build.py 构建本机推理库。"
    ) from exc

merge = lib.steady_merge
merge.argtypes = [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_void_p]
merge.restype = C.c_int


def fuse(groups):
    """Merge the per-model lists of [x1, y1, x2, y2, score, class]."""
    counts = [len(g) for g in groups]
    n = sum(counts)
    if not n:
        return []
    if n > 2**28 or len(groups) > 64:
        raise ValueError("Too many predictions or models")
    a = np.asarray(list(chain.from_iterable(groups)), dtype=np.float64, order="C")
    if a.shape != (n, 6):
        raise ValueError("Expected a sequence of xyxy, score, class")
    sizes = np.asarray(counts, dtype=np.int32)
    out = np.empty_like(a)
    used = merge(a.ctypes.data, sizes.ctypes.data, len(groups), n, out.ctypes.data)
    if used == -2:
        raise MemoryError("Cannot allocate fusion buffers")
    if used < 0:
        raise ValueError("Invalid detector scores or classes")
    return out[:used].tolist()
