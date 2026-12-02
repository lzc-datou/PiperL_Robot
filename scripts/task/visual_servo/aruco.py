"""Single-dictionary square observations and identity selection for visual Servo."""
from collections import Counter

import numpy as np

from scripts.task.common.aruco import aruco_dictionary, corner_detector, pnp_candidates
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
    error = options.get('max_reprojection_px', 2.)
    if (not isinstance(sizes, dict) or any(type(i) is not int or i < 0 or (count and i >= count) for i in sizes)
            or any(type(x) not in (int, float) or not np.isfinite(x) or x <= 0.
                   for x in [error, *sizes.values(), *([] if size is None else [size])])):
        raise ValueError('ArUco 边长、板号或重投影阈值无效')
    return name, count, size, sizes, error


def camera_target(marker):
    center = np.asarray(marker.center)
    direction = -np.asarray(marker.normal)  # Outward print normal points toward the camera.
    corners = np.asarray(marker.corners).reshape(4, 3)
    if (center[2] <= 0. or np.any(corners[:, 2] <= 0.) or center @ direction <= 0.):
        raise ValueError('ArUco 码位姿方向或深度无效')
    return CameraTarget(center, direction, corners=corners)


class SquareDetector:
    def __init__(self, options):
        name, _, self.size, self.sizes, self.max_error = options
        self.read = corner_detector(aruco_dictionary(name))
        self.previous = {}

    def detect(self, image, camera, stamp):
        import cv2

        quads = self.read(image)
        counts = Counter(i for i, _ in quads)
        self.previous = {i: sample for i, sample in self.previous.items() if 0 < stamp-sample.stamp <= .25}
        accepted = {}
        for marker_id, pixels in quads:
            size = self.sizes.get(marker_id, self.size)
            area = abs(cv2.contourArea(pixels.astype('float32')))
            # Require a complete square with usable edge sampling before PnP.
            if counts[marker_id] != 1 or size is None or not np.isfinite(pixels).all() or area < 64.:
                continue
            try:
                poses = pnp_candidates(marker_id, stamp, pixels, camera, size, self.max_error)
            except (ValueError, cv2.error):
                continue
            best = min(poses, key=lambda pose: pose.reprojection_px)
            prior = self.previous.get(marker_id)
            if prior is not None:
                comparable = [pose for pose in poses if pose.reprojection_px <= best.reprojection_px + .25]
                best = max(comparable, key=lambda pose: float(pose.normal @ prior.normal))
                if best.normal @ prior.normal < .5:
                    continue
            self.previous[marker_id] = best
            distance = np.linalg.norm(pixels.mean(axis=0)-[camera.width/2, camera.height/2])
            accepted[marker_id] = (best, area, float(distance))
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
