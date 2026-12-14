"""ArUco RGB-D geometry in metres, independent of ROS and motion control."""
from collections import deque
from dataclasses import replace
from itertools import pairwise

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.aruco import (
    Board, Camera, aruco_dictionary, corner_detector, square_corners, transform_points,
)

from scripts.task.common.board_depth import fit_native, fit_board


def unit(v):
    length = np.linalg.norm(v)
    if not np.isfinite(length) or length < 1e-9:
        raise ValueError('方向向量无效')
    return np.asarray(v, dtype=float)/length


def angle_deg(a, b):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b))))


def depth_array(data, height, width, step, encoding, bigendian, scale):
    kind = {'16UC1': 'u2', '32FC1': 'f4'}.get(encoding)
    if kind is None:
        raise ValueError(f'不支持深度编码 {encoding}')
    dtype = np.dtype(('>' if bigendian else '<')+kind)
    if step < width*dtype.itemsize or len(data) < height*step:
        raise ValueError('深度图长度或行步长错误')
    image = np.ndarray((height, width), dtype=dtype, buffer=bytes(data), strides=(step, dtype.itemsize))
    return image.astype(np.float32)*(scale if kind == 'u2' else 1.)


class Detector:
    def __init__(self, config):
        self.dictionary = aruco_dictionary(config['dictionary'])
        self.ids = set(config['ids'])
        if max(self.ids) >= len(self.dictionary.bytesList):
            raise ValueError('所选 ArUco 字典不包含全部板号')
        self.read_corners = corner_detector(self.dictionary)
        self.settings = config

    def detect_corners(self, image):
        detections = [(marker_id, uv) for marker_id, uv in self.read_corners(image) if marker_id in self.ids]
        if not detections:
            return [], {}
        # A single image cannot establish which physical plate owns a repeated ID.
        duplicate = {i for i, _ in detections if sum(k == i for k, _ in detections) > 1}
        rejected = {i: '同帧出现重复板号' for i in duplicate}
        detections = [(i, uv) for i, uv in detections if i not in duplicate]
        return detections, rejected

    def coarse(self, image, camera, stamp, depth=None, *, corners=None, measured_boards=None):
        candidates, rejected = corners if corners is not None else self.detect_corners(image)
        rejected = dict(rejected)
        low, high = self.settings['global_camera']['depth_range_m']
        boards = []
        for marker_id, pixels in candidates:
            try:
                if measured_boards is not None and marker_id in measured_boards:
                    board = measured_boards[marker_id]
                elif depth is not None:
                    board = self.fit_aligned_depth(marker_id, stamp, pixels, camera, depth, low, high)
                else:
                    raise ValueError('缺少有效的同步深度')
                if not low <= board.center[2] <= high:
                    raise ValueError('深度超出范围')
                boards.append(board)
            except ValueError as exc:
                rejected[marker_id] = str(exc)
        return boards, rejected

    def fit_aligned_depth(self, marker_id, stamp, pixels, camera, depth, low, high):
        xmin, ymin = np.maximum(np.floor(pixels.min(axis=0)).astype(int), 0)
        xmax, ymax = np.minimum(np.ceil(pixels.max(axis=0)).astype(int)+1, [camera.width, camera.height])
        region = depth[ymin:ymax, xmin:xmax]
        y, x = np.nonzero(np.isfinite(region) & (region >= low) & (region <= high))
        xy = np.c_[x+xmin, y+ymin]
        if len(xy) < self.settings['min_depth_points']:
            raise ValueError('全局码区域内深度点不足')
        points = camera.rays(xy)*region[y, x, None]
        return fit_board(marker_id, stamp, pixels, camera, points, xy, self.settings['min_depth_points'],
                         self.settings['plane_residual_m'], self.settings['plane_inlier_fraction'])

    def detect(self, image, depth, color, depth_camera, depth_to_color, stamp, *, corners=None):
        detections, rejected = corners if corners is not None else self.detect_corners(image)
        rejected = dict(rejected)
        if not detections:
            return [], rejected
        low, high = self.settings['depth_range_m']
        boards = []
        for marker_id, corners in detections:
            try:
                boards.append(fit_native(marker_id, stamp, corners, color, depth, depth_camera,
                    depth_to_color, low, high, self.settings['min_depth_points'],
                    self.settings['plane_residual_m'], self.settings['plane_inlier_fraction']))
            except ValueError as exc:
                rejected[marker_id] = str(exc)
        return boards, rejected


def tcp_goal(board, distance, roll=0., tool_x=None):
    z = -board.normal
    edge = board.corners[1]-board.corners[0] if tool_x is None else tool_x
    x = unit(edge-z*np.dot(edge, z))
    rot = np.column_stack((x, np.cross(z, x), z))
    if roll:
        rot = rot @ Rotation.from_rotvec([0., 0., roll]).as_matrix()
    return np.r_[board.center+distance*board.normal, Rotation.from_matrix(rot).as_quat()]


def alignment(board, actual):
    offset = actual[:3]-board.center
    normal_distance = float(offset @ board.normal)
    lateral = float(np.linalg.norm(offset-normal_distance*board.normal))
    angle = angle_deg(Rotation.from_quat(actual[3:]).as_matrix()[:, 2], -board.normal)
    return normal_distance, lateral, angle


def joints_at(history, stamp, max_gap):
    for left, right in reversed(tuple(pairwise(history))):
        t0, q0 = left
        t1, q1 = right
        if t0 <= stamp <= t1:
            if not 0. < t1-t0 <= max_gap:
                raise ValueError('曝光两侧关节反馈跨度超限')
            return q0+(q1-q0)*((stamp-t0)/(t1-t0)), t1-t0
    raise ValueError('缺少曝光两侧的实测关节反馈')


class Observations:
    """Confirm IDs on distinct exposures and smooth only in base_link."""
    def __init__(self, config):
        self.config = config
        self.recent = {}
        self.normal_stamps = {}
        self.boards = {}
        self.last_stamp = -np.inf

    def stable_depth(self, board, since):
        samples = list(self.recent.get(board.id, ()))
        samples = [item for item in samples if isinstance(item, Board) and item.stamp > since
                   and 0 <= board.stamp-item.stamp <= self.config['confirm_max_span_s']]
        return (self.normal_stamps.get(board.id) == board.stamp and board.inliers > 0 and len(samples) >= self.config['confirm_min_frames']
                and all(item.inliers > 0 and np.linalg.norm(item.center-board.center) <= self.config['lateral_tolerance_m']
                        and angle_deg(item.normal, board.normal) <= self.config['angle_tolerance_deg']
                        for item in samples))

    def update(self, stamp, boards):
        if stamp <= self.last_stamp:
            return {}
        self.last_stamp = stamp
        samples = {board.id: board for board in boards}
        changed = {}
        for marker_id, board in samples.items():
            history = self.recent.setdefault(marker_id, deque(maxlen=self.config['confirm_window_frames']))
            history.append(board)
            nearby = [old for old in history if stamp-old.stamp <= self.config['confirm_max_span_s']
                      and np.linalg.norm(old.center-board.center) <= self.config['confirm_position_m']]
            if len(nearby) < self.config['confirm_min_frames']:
                continue
            previous = self.boards.get(marker_id)
            normals = [old for old in nearby if isinstance(old, Board) and isinstance(board, Board)
                       and angle_deg(old.normal, board.normal) <= self.config['confirm_angle_deg']]
            if len(normals) >= self.config['confirm_min_frames']:
                normal = unit(np.mean([old.normal for old in normals], axis=0))
                result = replace(board, normal=normal)
                self.normal_stamps[marker_id] = stamp
            elif (previous is not None and stamp-self.normal_stamps[marker_id] <= self.config['vision_timeout_s']
                  and np.linalg.norm(previous.center-board.center) <= self.config['confirm_position_m']):
                result = replace(previous, stamp=stamp, inliers=0)
            else:
                continue
            center = np.median([old.center for old in nearby], axis=0)
            result = replace(result, center=center, corners=result.corners+(center-result.center))
            self.boards[marker_id] = changed[marker_id] = result
        return changed
