"""Image-space boxes in xyxy order, optionally followed by score and class."""

import numpy as np


def _intersection(a, b):
    left = np.maximum(a[:, None, :2], b[None, :, :2])
    right = np.minimum(a[:, None, 2:4], b[None, :, 2:4])
    return np.maximum(0.0, right - left).prod(-1)


def iou(a, b, eps=1e-12):
    """Pairwise intersection over union for N x 4 and M x 4 arrays."""
    inter = _intersection(a, b)
    area_a = np.prod(a[:, 2:4] - a[:, :2], axis=1)
    area_b = np.prod(b[:, 2:4] - b[:, :2], axis=1)
    return inter / np.maximum(area_a[:, None] + area_b[None, :] - inter, eps)


def cover(buds, flowers):
    """Maximum fraction of each bud box covered by any one open flower."""
    if not len(buds) or not len(flowers):
        return np.zeros(len(buds))
    area = np.prod(buds[:, 2:4] - buds[:, :2], axis=1)
    return (_intersection(buds, flowers) / np.maximum(area[:, None], 0.01)).max(1)
