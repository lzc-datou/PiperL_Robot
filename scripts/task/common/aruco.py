"""ArUco square geometry and decoding shared by the vision tasks."""
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation


def aruco_dictionary(name):
    import cv2

    aruco = getattr(cv2, 'aruco', None)
    if (not isinstance(name, str) or not name.startswith('DICT_')
            or aruco is None or not hasattr(aruco, name)):
        raise ValueError(f'OpenCV 不支持 ArUco 字典 {name}')
    return aruco.getPredefinedDictionary(getattr(aruco, name))


def corner_detector(dictionary):
    import cv2

    aruco = cv2.aruco
    modern = hasattr(aruco, 'ArucoDetector')
    params = aruco.DetectorParameters() if modern else aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    detect = (aruco.ArucoDetector(dictionary, params).detectMarkers if modern else
              lambda image: aruco.detectMarkers(image, dictionary, parameters=params))

    def read(image):
        corners, ids, _ = detect(image)
        if ids is None:
            return []
        return [(int(marker_id), pixels.reshape(4, 2)) for marker_id, pixels in zip(ids.ravel(), corners)]

    return read


def transform_points(transform, points):
    return points @ transform[:3, :3].T + transform[:3, 3]


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray

    def __post_init__(self):
        if (self.width <= 0 or self.height <= 0 or self.matrix.shape != (3, 3)
                or not np.isfinite(self.matrix).all() or not np.isfinite(self.distortion).all()
                or min(self.matrix[0, 0], self.matrix[1, 1]) <= 0
                or not np.allclose(self.matrix[2], [0., 0., 1.])):
            raise ValueError('相机内参无效')

    def rays(self, pixels):
        import cv2
        uv = cv2.undistortPoints(np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2),
                                 self.matrix, self.distortion).reshape(-1, 2)
        return np.c_[uv, np.ones(len(uv))]

    def project(self, points):
        if not np.any(self.distortion):
            normalized = points[:, :2]/points[:, 2, None]
            return normalized @ self.matrix[:2, :2].T+self.matrix[:2, 2]
        import cv2
        pixels, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), self.matrix, self.distortion)
        return pixels.reshape(-1, 2)

    def margin(self, points):
        if np.any(points[:, 2] <= 0.):
            return -np.inf
        pixels = self.project(points)
        return float(np.min(np.minimum(pixels, [self.width-1, self.height-1]-pixels)))


@dataclass(frozen=True)
class Board:
    id: int
    stamp: float
    center: np.ndarray
    normal: np.ndarray             # Points out of the printed side.
    corners: np.ndarray
    inliers: int = 0
    rms_m: float = 0.
    reprojection_px: float | None = None

    def in_frame(self, transform):
        return replace(self, center=transform_points(transform, self.center),
                       normal=transform[:3, :3] @ self.normal,
                       corners=transform_points(transform, self.corners))


def square_corners(size_m):
    # Print order: top-left, top-right, bottom-right, bottom-left. +Z is outward.
    return size_m/2*np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])


def pnp_candidates(marker_id, stamp, pixels, camera, size_m, max_error_px):
    import cv2
    square = square_corners(size_m)
    pixels = np.ascontiguousarray(pixels, dtype=np.float64)
    # IPPE can yield a degenerate orientation near a head-on square in OpenCV 4.6.
    for method in (cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE):
        count, rotations, translations, _ = cv2.solvePnPGeneric(
            square, pixels, camera.matrix, camera.distortion, flags=method)
        if not count:
            continue
        candidates = []
        for rvec, tvec in zip(rotations, translations):
            if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
                continue
            rotation = Rotation.from_rotvec(rvec.ravel()).as_matrix()
            center, normal = tvec.ravel(), rotation[:, 2]
            corners = square @ rotation.T+center
            if np.any(corners[:, 2] <= 0.) or center @ normal >= 0.:
                continue
            difference = camera.project(corners)-pixels
            rms = float(np.sqrt(np.mean(np.sum(difference*difference, axis=1))))
            if rms <= max_error_px:
                candidates.append(Board(marker_id, stamp, center, normal, corners, reprojection_px=rms))
        if candidates:
            return candidates
    raise ValueError('方形码 PnP 的朝向或重投影误差无效')
