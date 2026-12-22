"""ArUco square geometry and decoding shared by the vision tasks."""
from dataclasses import dataclass, replace

import numpy as np


def aruco_dictionary(name):
    import cv2

    aruco = getattr(cv2, 'aruco', None)
    if (not isinstance(name, str) or not name.startswith('DICT_')
            or aruco is None or not hasattr(aruco, name)):
        raise ValueError(f'OpenCV 不支持 ArUco 字典 {name}')
    return aruco.getPredefinedDictionary(getattr(aruco, name))


def corner_detector(dictionary, *, threshold_windows=None):
    import cv2

    aruco = cv2.aruco
    modern = hasattr(aruco, 'ArucoDetector')
    params = aruco.DetectorParameters() if modern else aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    if threshold_windows is not None:
        params.adaptiveThreshWinSizeMin, params.adaptiveThreshWinSizeMax, params.adaptiveThreshWinSizeStep = threshold_windows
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


def refine_square_normal(board, pixels, camera, size):
    """Refine a measured depth plane with observed square geometry when unambiguous."""
    import cv2
    if not isinstance(board, Board):
        return board
    # A low-residual plane that already reconstructs the metric square
    # need not inherit the normal ambiguity of near-frontal pixel corners.
    edges = np.linalg.norm(np.roll(board.corners, -1, axis=0)-board.corners, axis=1)
    if board.inliers >= 40 and board.rms_m <= .00015 and np.max(abs(edges-size)) <= .002:
        return board
    square = square_corners(size)
    uv = np.ascontiguousarray(pixels, dtype=np.float64).reshape(4, 2)
    try:
        success, rotations, translations, _ = cv2.solvePnPGeneric(
            square, uv, camera.matrix, camera.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        return board
    if not success:
        return board
    choices = []
    for rvec, tvec in zip(rotations, translations):
        rotation = cv2.Rodrigues(rvec)[0]
        normal = rotation[:, 2]
        corners = square @ rotation.T + tvec.ravel()
        if (not np.isfinite(corners).all() or corners[:, 2].min() <= 0 or
                normal @ board.center >= 0 or
                np.linalg.norm(tvec.ravel()-board.center) > max(.012, .06*board.center[2])):
            continue
        rms = np.sqrt(np.mean(np.sum((camera.project(corners)-uv)**2, axis=1)))
        if rms <= 1.:
            choices.append((rms, normal))
    if not choices:
        return board
    choices.sort(key=lambda x: x[0])
    rms, normal = choices[0]
    if len(choices)>1 and choices[1][0]-rms < .35:
        # A nearly front-facing square can explain the same pixels with two
        # distinct normals. Keep the depth result if it cannot resolve the tie.
        ranked = sorted(choices, key=lambda x: -float(x[1] @ board.normal))
        normal = ranked[0][1]
        if (normal @ ranked[1][1] < np.cos(np.deg2rad(6.))
                and normal @ board.normal-ranked[1][1] @ board.normal < .03):
            return board
        rms = ranked[0][0]
    if normal @ board.normal < np.cos(np.deg2rad(35.)):
        return board
    # Retain depth translation; place the measured corner rays on the refined plane.
    rays = camera.rays(uv)
    denominator = rays @ normal
    if np.any(denominator >= -.12):
        return board
    return replace(board, normal=normal, corners=rays*((board.center @ normal)/denominator)[:, None],
                   reprojection_px=float(rms))
