"""Depth ROI in native D405 coordinates."""

import numpy as np

from scripts.task.common.aruco import transform_points


def region_points(x, y, w, h, dep, optics):
    """Native depth backprojection plus colour reprojection, not resized depth."""
    dc = optics.depth
    corners = optics.color.rays([[x, y], [x + w, y], [x, y + h], [x + w, y + h]])
    uv = dc.project(corners @ optics.color_T_depth[:3, :3])
    x0, y0 = np.maximum(np.floor(uv.min(0)).astype(int) - 4, 0)
    x1, y1 = np.ceil(uv.max(0)).astype(int) + 5
    z = dep[y0:y1, x0:x1].astype(float) * optics.scale
    yy, xx = np.nonzero((z >= 0.070) & (z <= 0.50))
    if len(xx) == 0:
        raise ValueError('invalid_depth')
    native = np.c_[xx + x0, yy + y0]
    points = transform_points(optics.color_T_depth, dc.rays(native) * z[yy, xx, None])
    pixels = optics.color.project(points)
    return points, pixels, native
