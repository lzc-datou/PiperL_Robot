"""Project the observed board through a short candidate eye-in-hand motion."""
from collections import deque

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from scripts.tools.handeye_calibration.chessboard import camera_intrinsics
from .geometry import matrix


class CornerMotion:
    """Base-frame motion of ordered depth corners, including in-plane rotation."""
    def __init__(self):
        self.history = deque(maxlen=5)
        self.reset()

    def reset(self):
        self.history.clear()
        self.rates = None

    def observe(self, stamp, corners):
        self.rates = None
        if corners is None or not np.isfinite(corners).all():
            self.reset()
            return
        if self.history:
            t0, previous = self.history[-1]
            dt = stamp-t0
            if (not .008 <= dt <= .10 or previous.shape != corners.shape or
                    np.max(np.linalg.norm(corners-previous, axis=1)) > .25*dt+.002):
                self.reset()
        self.history.append((stamp, corners.copy()))
        if len(self.history) < 4:
            return
        t, points = zip(*self.history)
        t = np.array(t)-stamp
        y = np.asarray(points)
        if t[0] > -.09:
            return
        x = t-t.mean()
        rates = np.einsum('i,ijk->jk', x, y-y.mean(axis=0))/(x@x)
        residual = y-y.mean(axis=0)-x[:, None, None]*rates
        if (np.max(np.linalg.norm(residual, axis=2)) <= .0008 and
                np.max(np.linalg.norm(rates, axis=1)) <= .24):
            self.rates = rates

    def forecast(self, now, horizon):
        if self.rates is None:
            return None
        stamp, corners = self.history[-1]
        age = now-stamp
        if not 0. <= age <= .10:
            return None
        # Reuse the exact same points for shaping and final joint verification.
        return tuple(corners+self.rates*(age+dt) for dt in (.5*horizon, horizon))


class BoardView:
    def __init__(self, info, end_camera, config):
        self.k, self.d = camera_intrinsics(info)
        self.image_limit = np.array([info.width-1., info.height-1.])
        self.ec = end_camera
        self.horizon = config['view_prediction_s']
        self.safe_margin = config['view_margin_px']
        self.forecast = None
        self.pinhole = not np.any(self.d)

    def project(self, corners, camera):
        optical = (corners-camera[:3, 3]) @ camera[:3, :3]
        if np.any(optical[:, 2] <= 1e-5):
            return None, None
        if self.pinhole:
            uvz = optical @ self.k.T
            return uvz[:, :2]/uvz[:, 2, None], float(np.mean(optical[:, 2]))
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)
        pixels = pixels.reshape(-1, 2)
        if not np.isfinite(pixels).all():
            return None, None
        return pixels, float(np.mean(optical[:, 2]))

    def margin(self, pixels):
        return -np.inf if pixels is None else float(np.min(np.minimum(pixels, self.image_limit-pixels)))

    def predicted_margin(self, corners, tcp, twist):
        margin = np.inf
        for index, step in enumerate((.5*self.horizon, self.horizon)):
            predicted = tcp.copy()
            predicted[:3, 3] += twist[:3]*step
            predicted[:3, :3] = Rotation.from_rotvec(twist[3:]*step).as_matrix() @ tcp[:3, :3]
            future = corners if self.forecast is None else self.forecast[index]
            pixels, _ = self.project(future, predicted @ self.ec)
            margin = min(margin, self.margin(pixels))
        return margin

    def constraints(self, corners, tcp, twist):
        """Linearize pixel half-spaces at the candidate, including the camera lever.

        Called only when the exact nonlinear test rejects the first candidate.
        cv2 includes the configured distortion in the translation derivative.
        """
        pixels, _ = self.project(corners, tcp @ self.ec)
        if pixels is None:
            raise ValueError('当前板角无法投影')
        floor = min(self.margin(pixels), self.safe_margin)
        normals, limits = [], []
        for i, dt in enumerate((.5*self.horizon, self.horizon)):
            points = corners if self.forecast is None else self.forecast[i]
            rot, derivative = cv2.Rodrigues(twist[3:]*dt)
            offset = points-tcp[:3, 3]-dt*twist[:3]
            fixed = tcp[:3, :3] @ self.ec[:3, :3]
            optical = offset @ rot @ fixed-self.ec[:3, 3] @ self.ec[:3, :3]
            if np.min(optical[:, 2]) <= 1e-5:
                raise ValueError('预测角点深度无效')
            uv, proj = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)
            xyz = np.empty((len(points), 3, 6))
            xyz[:, :, :3] = -(rot @ fixed).T
            for axis, dr in enumerate(derivative.reshape(3, 3, 3)):
                xyz[:, :, axis+3] = offset @ dr @ fixed
            gradient = (proj[:, 3:6].reshape(-1, 2, 3) @ xyz).reshape(-1, 6)*dt
            uv = uv.ravel()-gradient @ twist
            normals.extend((-gradient, gradient))
            # Small linearization allowance, then verify exact pixels again.
            limits.extend((uv-floor-.25, np.tile(self.image_limit, len(points))-floor-.25-uv))
        return np.vstack(normals), np.concatenate(limits)

    def shape(self, corners, actual, twist, speed_limit):
        tcp = matrix(actual)
        camera = tcp @ self.ec
        pixels, depth = self.project(corners, camera)
        margin = self.margin(pixels)
        if self.predicted_margin(corners, tcp, twist) >= self.safe_margin:
            return twist, margin, False
        if not np.any(twist) or pixels is None:
            return np.zeros(6), margin, bool(np.any(twist))

        candidate = twist.copy()
        for factor in (.75, .5, .25):
            candidate[3:] = twist[3:]*factor
            if self.predicted_margin(corners, tcp, candidate) >= self.safe_margin:
                return candidate, margin, True

        # Shift the camera toward the board within its image plane. Restrict
        # this motion to a fraction of the operator's current speed cap.
        offset = (pixels.min(axis=0)+pixels.max(axis=0)-self.image_limit)*.5
        shift = camera[:3, :2] @ (offset*depth/np.diag(self.k)[:2])/self.horizon
        shift *= min(1., .4*speed_limit/max(np.linalg.norm(shift), 1e-12))
        recenter = np.r_[shift, np.zeros(3)]
        candidate[3:] = 0.
        candidates = (candidate, recenter)
        best = max(candidates, key=lambda v: self.predicted_margin(corners, tcp, v))
        floor = min(margin, self.safe_margin)
        if self.predicted_margin(corners, tcp, best) > floor:
            return best, margin, True
        return np.zeros(6), margin, True

    def joint_scale(self, corners, actual, realized):
        """Bound the actual Jacobian twist after the joint solver trades axes."""
        tcp = matrix(actual)
        return self.joint_scale_at(corners, tcp, realized)

    def joint_scale_at(self, corners, tcp, realized):
        """Project all three instants in one lens call on the unconstrained path."""
        dt = .5*self.horizon
        rot = cv2.Rodrigues(realized[3:]*dt)[0]
        p = tcp[:3, 3]
        dp = realized[:3]*dt
        mid, end = (corners, corners) if self.forecast is None else self.forecast
        # (P-base_p(t)) R(t) maps each row to the initial orientation.
        # The fixed hand-eye offset is applied after the time-varying swing.
        stacked = np.concatenate((corners-p, (mid-p-dp) @ rot, (end-p-2.*dp) @ (rot @ rot)))
        optical = (stacked @ tcp[:3, :3]-self.ec[:3, 3]) @ self.ec[:3, :3]
        if np.min(optical[:, 2]) > 1e-5:
            if self.pinhole:
                uvz = optical @ self.k.T
                uv = uvz[:, :2]/uvz[:, 2, None]
            else:
                uv = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)
            if self.margin(uv) > self.safe_margin+1e-6:
                return 1.
        # The frame can already be close to the edge. Use the original
        # admissible floor and exact reduced-speed checks in that case.
        pixels, _ = self.project(corners, tcp @ self.ec)
        if pixels is None:
            return 0.
        floor = min(self.margin(pixels), self.safe_margin)
        for factor in (1., .5, .25):
            if self.predicted_margin(corners, tcp, realized*factor) >= floor:
                return factor
        return 0.
