"""Feedback-based completion and release-to-rearm for single-axis pendant increments."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

LINEAR_STEPS = (.0001, .001, .01)
ANGULAR_STEPS = tuple(np.deg2rad([.1, 1., 5.]))


@dataclass
class IncrementSettings:
    enabled: bool = False
    linear_m: float = .001
    angular_rad: float = float(np.deg2rad(1.))

    def __post_init__(self):
        if not (any(abs(self.linear_m-v) < 1e-10 for v in LINEAR_STEPS) and
                any(abs(self.angular_rad-v) < 1e-10 for v in ANGULAR_STEPS)):
            raise ValueError('请选择支持的步长')


@dataclass
class JogIncrement:
    status: str = ''
    armed: bool = True
    progress: float = 0.
    length: float = 0.
    rotational: bool = False
    start: np.ndarray | None = None
    axis: np.ndarray | None = None
    sign: float = 0.
    settled_since: float | None = None
    best: float = 0.
    progress_time: float = 0.

    def info(self, pose=None):
        progress = self.progress if pose is None else self._travel(pose)
        return dict(status=self.status, rotational=self.rotational, progress=progress, length=self.length)

    def release(self):
        if self.status == '步进中':
            self.status = '步进已取消'
        self.armed = True

    def _travel(self, pose):
        if self.rotational:
            delta = Rotation.from_matrix(pose[:3, :3] @ self.start[:3, :3].T).as_rotvec()
        else:
            delta = pose[:3, 3] - self.start[:3, 3]
        return float(delta @ self.axis)

    def limit(self, settings, axis_index, sign, axis_base, measured, tail, feedback_time, twist, dt):
        if self.armed:
            self.__init__(status='步进中', armed=False, sign=sign, start=measured.copy(),
                          axis=sign * axis_base, rotational=axis_index >= 3,
                          length=settings.angular_rad if axis_index >= 3 else settings.linear_m,
                          progress_time=feedback_time)
        if sign != self.sign and self.status == '步进中':
            self.status = '步进已取消'
        self.progress = self._travel(measured)
        if self.status != '步进中':
            return np.zeros(6)
        tail_progress = self._travel(tail)
        tolerance = min(.1 * self.length, np.deg2rad(.04) if self.rotational else .00004)
        if abs(self.length-self.progress) <= tolerance and abs(self.length-tail_progress) <= tolerance:
            if self.settled_since is None:
                self.settled_since = feedback_time
            if feedback_time - self.settled_since >= .12:
                self.status = '步进完成'
            return np.zeros(6)
        self.settled_since = None
        closeness = self.length - abs(self.length - self.progress)
        if closeness > self.best + .25 * tolerance:
            self.best, self.progress_time = closeness, feedback_time
        if feedback_time - self.progress_time > 1.2:
            self.status = '步进受限'
            return np.zeros(6)
        remaining = self.length - tail_progress
        if abs(remaining) <= .25 * tolerance:
            return np.zeros(6)  # The queued endpoint is already on target.
        speed = float(np.linalg.norm(twist[3:] if self.rotational else twist[:3]))
        # The admitted tail already includes queued travel. Decelerate as the
        # remaining distance shrinks and never request more than one tail step.
        acceleration = np.deg2rad(30.) if self.rotational else .025
        speed_limit = min(np.sqrt(2. * acceleration * abs(remaining)), abs(remaining) / (3. * dt))
        return twist * np.sign(remaining) * min(1., speed_limit / max(speed, 1e-12))
