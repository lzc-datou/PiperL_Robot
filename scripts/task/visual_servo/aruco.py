"""Single-dictionary square observations and identity selection for visual Servo."""
from collections import Counter

import numpy as np

from scripts.task.common.aruco import Board, aruco_dictionary, corner_detector, refine_square_normal, square_corners
from scripts.task.common.board_depth import fit_native
from .geometry import CameraTarget

FRAME_TOPIC = '/piper_servo/vision/aruco_frame'
PREVIEW_TOPIC = '/piper_servo/vision/preview'
SIM_DICTIONARY = 'DICT_5X5_1000'
AUTO_ID = -1
CONFIRM_FRAMES = 3


def aruco_settings(config, sim=False):
    options = config.get('aruco', {})
    allowed = {'dictionary', 'marker_size_m', 'marker_sizes_m', 'max_reprojection_px'}
    if not isinstance(options, dict) or options.keys() - allowed:
        raise ValueError('aruco 配置字段无效')
    name = options.get('dictionary')
    if name is None and sim:
        name = SIM_DICTIONARY
    count = len(aruco_dictionary(name).bytesList) if name is not None else 0
    size = options.get('marker_size_m', .060)
    sizes = options.get('marker_sizes_m', {})
    if (not isinstance(sizes, dict) or any(type(i) is not int or i < 0 or (count and i >= count) for i in sizes)
            or any(type(x) not in (int, float) or not np.isfinite(x) or x <= 0.
                   for x in [*sizes.values(), *([] if size is None else [size])])):
        raise ValueError('ArUco 边长或板号无效')
    return name, count, size, sizes


def camera_target(marker):
    center = np.asarray(marker.center)
    if np.all(np.asarray(marker.normal) == 0.):
        corners = np.asarray(marker.corners).reshape(4, 3)
        return CameraTarget(center, corners=corners if np.all(corners[:, 2] > 0.) else None)
    direction = -np.asarray(marker.normal)  # Outward print normal points toward the camera.
    corners = np.asarray(marker.corners).reshape(4, 3)
    if (center[2] <= 0. or np.any(corners[:, 2] <= 0.) or center @ direction <= 0.):
        raise ValueError('ArUco 码位姿方向或深度无效')
    return CameraTarget(center, direction, corners=corners)


def refine_border(gray, pixels):
    """Fit the four outer black edges independently, without a size or pose prior."""
    import cv2

    orig = np.asarray(pixels, dtype=float).reshape(4, 2)
    edges = np.roll(orig, -1, axis=0)-orig
    lengths = np.linalg.norm(edges, axis=1)
    if (lengths.min() < 60. or gray.ndim != 2 or np.min(orig) < 4. or
            np.min(np.array(gray.shape[::-1])-orig) < 5.):
        return pixels
    # ArUco returns clockwise corners in image coordinates. Sample contrast
    # from the white background into the printed border, excluding corners.
    inward = np.column_stack((-edges[:, 1], edges[:, 0]))/lengths[:, None]
    along = np.linspace(.06, .94, 96)
    offsets = np.arange(-3., 3.1, .5)
    strips = (orig[:, None, None, :]+edges[:, None, None, :]*along[None, :, None, None]+
              inward[:, None, None, :]*offsets[None, None, :, None])
    samples = cv2.remap(gray, strips.reshape(-1, len(offsets), 2).astype(np.float32),
                        None, cv2.INTER_LINEAR).reshape(4, -1, len(offsets)).astype(float)
    contrast = samples[:, :, 0]-samples[:, :, -1]
    weight = np.maximum(0., -np.diff(samples, axis=2))
    shift = (weight @ (.5*(offsets[1:]+offsets[:-1])))/np.maximum(1., weight.sum(axis=2))
    good = (contrast > 60.) & (abs(shift-np.median(shift, axis=1)[:, None]) < .95)
    if good.sum(axis=1).min() < .80*len(along):
        return pixels
    w = good/good.sum(axis=1)[:, None]
    center = w @ along
    dx = along-center[:, None]
    slope = (w*dx*shift).sum(axis=1)/(w*dx**2).sum(axis=1)
    start = orig+inward*((w*shift).sum(axis=1)-slope*center)[:, None]
    line = edges+inward*slope[:, None]
    normals = np.column_stack((-line[:, 1], line[:, 0]))/lengths[:, None]
    rhs = (normals*start).sum(axis=1)
    system = np.stack((normals, np.roll(normals, 1, axis=0)), axis=1)
    if np.min(abs(np.linalg.det(system))) < .25:
        return pixels
    fitted = np.linalg.solve(system, np.stack((rhs, np.roll(rhs, 1)), axis=1)[:, :, None])[:, :, 0]
    return fitted if np.max(np.linalg.norm(fitted-orig, axis=1)) < 2. else pixels


class SquareDetector:
    def __init__(self, options, *, refine_normal=False, fit_edges=False):
        self.fit_edges = fit_edges
        if refine_normal:
            raise ValueError("纯深度任务要求 aruco_refine_normal 为 false")
        name, _, self.size, self.sizes = options
        self.read = corner_detector(aruco_dictionary(name))

    def detect(self, image, camera, stamp, depth, depth_camera, extrinsic):
        import cv2

        quads = self.read(image)
        if self.fit_edges:
            quads = [(key, refine_border(image, corners)) for key, corners in quads]
        counts = Counter(i for i, _ in quads)
        accepted = {}
        for marker_id, pixels in quads:
            area = abs(cv2.contourArea(pixels.astype('float32')))
            if counts[marker_id] != 1 or area < 64.:
                continue
            try:
                board = fit_native(marker_id, stamp, pixels, camera, depth, depth_camera, extrinsic)
            except (ValueError, cv2.error):
                continue
            distance = np.linalg.norm(pixels.mean(axis=0)-[camera.width/2, camera.height/2])
            accepted[marker_id] = (board, area, float(distance))
        return quads, accepted


class ArucoSelection:
    """One lock per tracking session, with confirmation on distinct exposures."""
    def __init__(self, max_gap):
        self.max_gap = max_gap
        self.requested = AUTO_ID
        self.reset()

    def reset(self):
        self.locked = None
        self.counts = {}
        self.previous_stamp = 0.

    def choose(self, markers, stamp):
        if self.locked is not None:
            return markers.get(self.locked)
        candidates = [m for m in markers.values() if self.requested in (AUTO_ID, m.id)]
        previous = self.counts if 0 < stamp-self.previous_stamp <= self.max_gap else {}
        self.previous_stamp = stamp
        self.counts = {m.id: previous.get(m.id, 0)+1 for m in candidates}
        ready = [m for m in candidates if self.counts[m.id] >= CONFIRM_FRAMES]
        if not ready:
            return None
        target = min(ready, key=lambda m: (-m.area_px, m.center_distance_px, m.id))
        self.locked = target.id
        return target
