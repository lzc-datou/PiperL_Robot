"""ArUco RGB-D geometry in metres, independent of ROS and motion control."""
from collections import deque
from dataclasses import dataclass, replace
from itertools import pairwise

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.aruco import (
    Board, Camera, aruco_dictionary, corner_detector, pnp_candidates, square_corners, transform_points,
)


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


def fit_board(marker_id, stamp, corners_2d, camera, points, pixels,
              min_points=40, residual_m=.003, inlier_fraction=.60):
    corners_2d = np.asarray(corners_2d, dtype=float).reshape(4, 2)
    inner = corners_2d.mean(axis=0)+.76*(corners_2d-corners_2d.mean(axis=0))
    edges = np.roll(inner, -1, axis=0)-inner
    delta = pixels[:, None, :]-inner
    side = edges[:, 0]*delta[:, :, 1]-edges[:, 1]*delta[:, :, 0]
    mask = np.all(side >= 0, axis=1) | np.all(side <= 0, axis=1)
    samples, image_xy = points[mask], pixels[mask]
    if len(samples) < min_points:
        raise ValueError('码区域内有效深度不足')
    stride = max(1, len(samples)//900)
    samples, image_xy = samples[::stride], image_xy[::stride]
    triples = samples[np.random.default_rng(0).integers(len(samples), size=(72, 3))]
    normals = np.cross(triples[:, 1]-triples[:, 0], triples[:, 2]-triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    good = lengths > 1e-9
    if not np.any(good):
        raise ValueError('板面深度点近似共线')
    normals = normals[good]/lengths[good, None]
    origins = triples[good, 0]
    errors = np.abs(samples @ normals.T - np.sum(normals*origins, axis=1))
    counts = np.sum(errors <= residual_m, axis=0)
    use = errors[:, int(np.argmax(counts))] <= residual_m
    if int(np.sum(use)) < max(min_points, inlier_fraction*len(samples)):
        raise ValueError('板面内点比例不足')
    if np.any(np.ptp(image_xy[use], axis=0) < .45*np.ptp(inner, axis=0)):
        raise ValueError('板面深度覆盖不足')
    cloud = samples[use]
    origin = np.mean(cloud, axis=0)
    _, singular, vh = np.linalg.svd(cloud-origin, full_matrices=False)
    if singular[1] < .08*singular[0]:
        raise ValueError('板面内点集中在窄条')
    normal = vh[-1]
    if normal @ origin > 0:
        normal = -normal
    rays = camera.rays(corners_2d)
    a, b = np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3])
    intersection = np.cross(a, b)
    if abs(intersection[2]) < 1e-10:
        raise ValueError('码中心射线无效')
    rays = np.vstack((intersection/intersection[2], rays))
    cosine = rays @ normal
    if np.any(cosine > -.12):
        raise ValueError('板面视角过斜')
    ranges = (normal @ origin)/cosine
    xyz = rays*ranges[:, None]
    rms = float(np.sqrt(np.mean(np.square((cloud-origin) @ normal))))
    if np.any(ranges <= 0) or rms > residual_m:
        raise ValueError('板面拟合残差或中心深度无效')
    return Board(marker_id, stamp, xyz[0], normal, xyz[1:], len(cloud), rms)


class Detector:
    def __init__(self, config):
        self.dictionary = aruco_dictionary(config['dictionary'])
        self.ids = set(config['ids'])
        if max(self.ids) >= len(self.dictionary.bytesList):
            raise ValueError('所选 ArUco 字典不包含全部板号')
        self.read_corners = corner_detector(self.dictionary)
        self.settings = config
        self.depth_rays = None
        self.depth_model = None

    def detect_corners(self, image):
        detections = [(marker_id, uv) for marker_id, uv in self.read_corners(image) if marker_id in self.ids]
        if not detections:
            return [], {}
        # A single image cannot establish which physical plate owns a repeated ID.
        duplicate = {i for i, _ in detections if sum(k == i for k, _ in detections) > 1}
        rejected = {i: '同帧出现重复板号' for i in duplicate}
        detections = [(i, uv) for i, uv in detections if i not in duplicate]
        return detections, rejected

    def coarse(self, image, camera, stamp, depth=None):
        import cv2
        candidates, rejected = self.detect_corners(image)
        options = self.settings['global_camera']
        low, high = options['depth_range_m']
        boards = []
        for marker_id, pixels in candidates:
            try:
                poses = pnp_candidates(marker_id, stamp, pixels, camera, self.settings['marker_size_m'],
                                       options['max_reprojection_error_px'])
                poses = [pose for pose in poses if low <= pose.center[2] <= high]
                if not poses:
                    raise ValueError('PnP 位姿超出全局相机量程')
                board = min(poses, key=lambda pose: pose.reprojection_px)
                if depth is not None:
                    try:
                        measured = self.fit_aligned_depth(marker_id, stamp, pixels, camera, depth, low, high)
                    except ValueError:
                        measured = None
                    if measured is not None:
                        match = min(poses, key=lambda pose: np.linalg.norm(pose.center-measured.center)
                                    + self.settings['marker_size_m']*np.deg2rad(
                                        angle_deg(pose.normal, measured.normal)))
                        size = np.mean(np.linalg.norm(np.roll(measured.corners, -1, axis=0)-measured.corners,
                                                      axis=1))
                        if (abs(size-self.settings['marker_size_m']) > self.settings['marker_size_m']*.20
                                or np.linalg.norm(match.center-measured.center) > self.settings['confirm_position_m']
                                or angle_deg(match.normal, measured.normal) > self.settings['confirm_angle_deg']):
                            raise ValueError('全局深度与图像位姿不一致')
                        board = replace(measured, reprojection_px=match.reprojection_px)
                boards.append(board)
            except (ValueError, cv2.error) as exc:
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

    def detect(self, image, depth, color, depth_camera, depth_to_color, stamp):
        detections, rejected = self.detect_corners(image)
        if not detections:
            return [], rejected
        if (self.depth_model is None or not np.array_equal(depth_camera.matrix, self.depth_model.matrix)
                or not np.array_equal(depth_camera.distortion, self.depth_model.distortion)
                or self.depth_rays.shape[:2] != depth.shape):
            y, x = np.indices(depth.shape)
            self.depth_rays = depth_camera.rays(np.c_[x.ravel(), y.ravel()]).reshape(*depth.shape, 3)
            self.depth_model = depth_camera
        low, high = self.settings['depth_range_m']
        valid = np.isfinite(depth) & (depth >= low) & (depth <= high)
        if not np.any(valid):
            rejected.update({i: '深度图没有有效量程内的点' for i, _ in detections})
            return [], rejected
        points = transform_points(depth_to_color, self.depth_rays[valid]*depth[valid, None])
        points = points[points[:, 2] > 0.]
        projected = color.project(points) if len(points) else np.empty((0, 2))
        boards = []
        for marker_id, corners in detections:
            try:
                boards.append(fit_board(marker_id, stamp, corners, color, points, projected,
                    self.settings['min_depth_points'], self.settings['plane_residual_m'],
                    self.settings['plane_inlier_fraction']))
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


class LocalReference:
    """Rate-limit a verified TCP pose with a continuous base-frame velocity."""
    def __init__(self, pose, now, speed, acceleration, max_dt):
        self.pose = pose.copy()
        self.now = now
        self.speed = speed
        self.acceleration = acceleration
        self.max_dt = max_dt
        self.velocity = np.zeros(6)

    def update(self, goal, now):
        dt = min(now-self.now, self.max_dt)
        if dt <= 0.:
            return self.pose
        self.now = now
        orientation = Rotation.from_quat(self.pose[3:])
        delta = np.r_[goal[:3]-self.pose[:3], (Rotation.from_quat(goal[3:])*orientation.inv()).as_rotvec()]
        for axes, speed, acceleration in zip((slice(0, 3), slice(3, 6)), self.speed, self.acceleration):
            remaining = np.linalg.norm(delta[axes])
            limit = min(speed, np.sqrt(2*acceleration*remaining))
            desired = delta[axes]*min(1/dt, limit/remaining) if remaining else np.zeros(3)
            change = desired-self.velocity[axes]
            magnitude = np.linalg.norm(change)
            if magnitude > acceleration*dt:
                change *= acceleration*dt/magnitude
            self.velocity[axes] += change
        self.pose = np.r_[self.pose[:3]+self.velocity[:3]*dt,
                          (Rotation.from_rotvec(self.velocity[3:]*dt)*orientation).as_quat()]
        return self.pose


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
        self.recent = deque(maxlen=config['confirm_window_frames'])
        self.boards = {}
        self.last_stamp = -np.inf

    def update(self, stamp, boards):
        if stamp <= self.last_stamp:
            return {}
        self.last_stamp = stamp
        samples = {board.id: board for board in boards}
        self.recent.append(samples)
        changed = {}
        for marker_id, board in samples.items():
            nearby = [old[marker_id] for old in self.recent if marker_id in old and
                      stamp-old[marker_id].stamp <= self.config['confirm_max_span_s']
                      and np.linalg.norm(old[marker_id].center-board.center) <= self.config['confirm_position_m']
                      and angle_deg(old[marker_id].normal, board.normal) <= self.config['confirm_angle_deg']]
            if len(nearby) < self.config['confirm_min_frames']:
                continue
            previous = self.boards.get(marker_id)
            tau = self.config['filter_s']
            if (previous is not None and stamp-previous.stamp <= self.config['confirm_max_span_s']
                    and np.linalg.norm(previous.center-board.center) <= self.config['confirm_position_m']
                    and angle_deg(previous.normal, board.normal) <= self.config['confirm_angle_deg']):
                alpha = -np.expm1(-(stamp-previous.stamp)/tau)
                board = replace(board, center=previous.center+alpha*(board.center-previous.center),
                                normal=unit(previous.normal+alpha*(board.normal-previous.normal)),
                                corners=previous.corners+alpha*(board.corners-previous.corners))
            else:
                board = replace(board, center=np.mean([item.center for item in nearby], axis=0),
                                normal=unit(np.mean([item.normal for item in nearby], axis=0)),
                                corners=np.mean([item.corners for item in nearby], axis=0))
            self.boards[marker_id] = changed[marker_id] = board
        return changed
