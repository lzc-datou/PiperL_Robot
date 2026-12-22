"""Single RGB square, metric object points in print order, +Z out of the ink.

Only raw pixel measurements and the matching CameraInfo enter this module.
The previous exposure may disambiguate two fits, never replace a missing fit.
"""
from functools import lru_cache

import cv2
import numpy as np

from scripts.task.common.aruco import Board, corner_detector, square_corners


class ObservationWindow:
    """Camera-frame repeatability in read-only preview. Never feeds control."""
    def __init__(self, distance):
        self.distance = distance
        self.frames = []

    def add(self, board):
        self.frames.append(board)
        if len(self.frames) < 150:
            return None
        boards = [frame for frame in self.frames if frame is not None]
        self.frames.clear()
        ids = {b.id for b in boards}
        result = dict(valid=len(boards), ids=sorted(ids))
        if len(boards) < 2 or len(ids) != 1:
            return result
        # Board.normal points outwards. The desired TCP lies on that side.
        centers = np.array([b.center for b in boards])
        normals = np.array([b.normal for b in boards])
        points = centers+self.distance*normals
        delta = 1000.*np.linalg.norm(points-points.mean(0), axis=1)
        result.update(center_rms_mm=float(1000.*np.linalg.norm(np.std(centers, axis=0))),
                      workpoint_rms_mm=float(np.sqrt(np.mean(delta**2))),
                      workpoint_p95_mm=float(np.percentile(delta, 95)),
                      workpoint_peak_mm=float(delta.max()),
                      longest_gap_ms=float(1000.*np.diff([b.stamp for b in boards]).max()))
        return result


def color_search(dictionary, *, fallback=True):
    """Search the full field at half scale, localise the border at native scale."""
    native = corner_detector(dictionary)
    reduced = corner_detector(dictionary, threshold_windows=(5, 17, 12))

    def read(gray):
        h, w = gray.shape
        if w < 640 or h < 480 or w % 2 or h % 2:
            return native(gray) if fallback else []
        quads = reduced(cv2.resize(gray, (w//2, h//2), interpolation=cv2.INTER_AREA))
        if not quads:
            return native(gray) if fallback else []
        result = []
        for key, uv in quads:
            # resize maps pixel centres, including the half-pixel offset.
            full = 2.*uv+.5
            if np.all(full >= 6.) and np.all(full < [w-6, h-6]):
                cv2.cornerSubPix(gray, full, (5, 5), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, .01))
            result.append((key, full))
        return result
    return read


def select_pose(choices, previous=None, older=None):
    """Reject ambiguous branches unless recent motion clearly resolves the tie."""
    if not choices:
        raise ValueError('没有通过校验的正深度 PnP 解')
    choices = sorted(choices, key=lambda b: b.reprojection_px)
    best = choices[0]
    # LM often takes both IPPE seeds to the same optimum. Only consider a
    # true alternate branch with a comparable residual and a distinct normal.
    for other in choices[1:]:
        if other.reprojection_px - best.reprojection_px > .10:
            break
        if best.normal @ other.normal > np.cos(np.deg2rad(3.)):
            continue
        if (previous is None or previous.id != best.id
                or not 0 < best.stamp-previous.stamp <= .10):
            raise ValueError('平面 PnP 双解缺少可靠历史')
        angles = np.rad2deg(np.arccos(np.clip(
            [b.normal @ previous.normal for b in (best, other)], -1., 1.)))
        # Use two measured normals only for a close vote, never extrapolate a pose.
        if (abs(angles[1]-angles[0]) < 2. and older is not None and older.id == best.id
                and 0 < previous.stamp-older.stamp <= .10):
            ratio = (best.stamp-previous.stamp)/(previous.stamp-older.stamp)
            if .5 <= ratio <= 1.5 and previous.normal @ older.normal > np.cos(np.deg2rad(4.)):
                prediction = previous.normal+ratio*(previous.normal-older.normal)
                prediction /= np.linalg.norm(prediction)
                vote = np.rad2deg(np.arccos(np.clip(
                    [b.normal @ prediction for b in (best, other)], -1., 1.)))
                if vote.min() <= 1. and vote.argmin() == angles.argmin() and angles.min() <= 4.:
                    angles = vote
        if min(angles) > 2. + 100.*(best.stamp-previous.stamp) or abs(angles[1]-angles[0]) < 2.:
            raise ValueError('平面 PnP 双解无法消歧')
        if angles[1] < angles[0]:
            best = other
    return best


@lru_cache(maxsize=16)
def _object_points(size):
    points = square_corners(size)
    points.setflags(write=False)
    return points


def solve_square(camera, pixels, size, marker_id, stamp, *, method='ippe_lm',
                 max_rms_px=1., previous=None, older=None, diagnostics=None):
    """Fit a known outer black border and return a Board in the optical frame."""
    uv = np.ascontiguousarray(pixels, dtype=np.float64)
    contour = uv.astype(np.float32)
    if (uv.shape != (4, 2) or not np.isfinite(uv).all() or np.any(uv < 1.)
            or np.any(uv > [camera.width-2, camera.height-2])
            or not cv2.isContourConvex(contour)
            or cv2.contourArea(contour, oriented=True) < 64.
            or not np.isfinite(stamp) or stamp <= 0 or not 0. < size < 1.
            or not 0. < max_rms_px <= 1.):
        raise ValueError('PnP 角点、尺寸、时间或阈值无效')
    square = _object_points(size)
    inputs = square, uv, camera.matrix, camera.distortion
    choices = []

    def reject(reason, **values):
        if diagnostics is not None:
            diagnostics.setdefault('pose_rejections', []).append(dict(reason=reason, **values))

    def check(rvec, tvec):
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            return reject('nonfinite')
        rotation = cv2.Rodrigues(rvec)[0]
        center, normal = tvec.reshape(3), rotation[:, 2]
        corners = square @ rotation.T + center
        if not .07 <= center[2] <= .50 or np.any(corners[:, 2] <= 0.):
            return reject('depth', z_m=float(center[2]))
        if not normal @ center < -.12*np.linalg.norm(center):
            return reject('normal')
        residual = camera.project(corners)-uv
        rms = float(np.sqrt(np.vdot(residual, residual)/4.))
        if rms <= max_rms_px:
            choices.append(Board(marker_id, stamp, center, normal, corners, reprojection_px=rms))
        else:
            reject('reprojection', rms_px=rms)

    if method == 'ippe_lm':
        try:
            _, rotations, translations, _ = cv2.solvePnPGeneric(*inputs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            rotations, translations = (), ()
        if not len(rotations):
            reject('no_ippe_solution')
        for rvec, tvec in zip(rotations, translations):
            if np.isfinite(rvec).all() and np.isfinite(tvec).all():
                try:
                    check(*cv2.solvePnPRefineLM(*inputs, rvec, tvec))
                except cv2.error:
                    reject('refinement')
            else:
                reject('nonfinite')
    elif method != 'iterative':
        raise ValueError('未知 PnP 算法')
    # Some OpenCV versions return two identical, back-facing seeds at
    # exactly frontal views. Allow a fresh iterative initialization only if
    # the *undistorted* quad is consistent with a fronto-parallel square.
    if not choices and method == 'ippe_lm':
        xy = cv2.undistortPoints(uv, camera.matrix, camera.distortion).reshape(4, 2)
        side = np.roll(xy, -1, axis=0)-xy
        mean = np.linalg.norm(side, axis=1).mean()
        if (not np.isfinite(mean) or mean <= 0. or np.linalg.norm(side[0]+side[2]) > .01*mean
                or np.ptp(np.linalg.norm(side, axis=1)) > .01*mean
                or abs(side[0] @ side[1]) > .01*mean**2):
            raise ValueError('倾斜码未取得可信的 IPPE 解')
    if not choices:
        ok, rvec, tvec = cv2.solvePnP(*inputs, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            check(rvec, tvec)
    return select_pose(choices, previous, older)


class SquarePnP:
    """One physical marker. Discard temporal context on a gap, ID or lens change."""
    def __init__(self, solver, max_rms_px):
        self.solver, self.max_rms_px = solver, max_rms_px
        self.reset()

    def reset(self):
        self.previous = self.older = self.camera = None

    def measure(self, marker_id, stamp, pixels, camera, size, *, diagnostics=None):
        prior = self.previous if camera is self.camera else None
        older = self.older if prior is not None else None
        self.reset()
        result = solve_square(camera, pixels, size, marker_id, stamp, method=self.solver,
                              max_rms_px=self.max_rms_px, previous=prior, older=older, diagnostics=diagnostics)
        self.older = prior
        self.previous, self.camera = result, camera
        return result


def recover_id(gray, read, previous, stamp, camera):
    """LK only locates an ROI. Require independent decoding on this exposure."""
    if previous is None:
        return []
    last, lens, old, key, corners = previous
    if lens is not camera or not 0 < stamp-last <= .10 or gray.shape != old.shape:
        return []
    src = np.ascontiguousarray(corners, np.float32)
    try:
        dst, ok, _ = cv2.calcOpticalFlowPyrLK(old, gray, src, None, maxLevel=2)
        if dst is None or not ok.all() or not np.isfinite(dst).all():
            return []
        back, ok, _ = cv2.calcOpticalFlowPyrLK(gray, old, dst, None, maxLevel=2)
        if back is None or not ok.all() or not np.all(np.linalg.norm(back-src, axis=1) < 1.5):
            return []
        pad = max(12., .3*np.ptp(dst, axis=0).max())
        lo = np.maximum(np.floor(dst.min(0)-pad).astype(int), 0)
        hi = np.minimum(np.ceil(dst.max(0)+pad).astype(int), gray.shape[::-1])
        roi = gray[lo[1]:hi[1], lo[0]:hi[0]]
        if not roi.size:
            return []
        hits = read(cv2.normalize(roi, None, 0, 255, cv2.NORM_MINMAX))
        if len(hits) == 1 and hits[0][0] == key:
            pixels = hits[0][1]+lo.astype(np.float32)
            if np.max(np.linalg.norm(pixels-dst, axis=1)) <= 3.:
                return [(key, pixels)]
    except cv2.error:
        pass
    return []
