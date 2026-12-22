"""Approved, time-stamped work point in base_link. Roll is a reference, not a sixth task."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import normalized_pose, vector


@dataclass(frozen=True)
class TrackingTarget:
    pose: np.ndarray
    stamp: float
    source: str
    revision: int
    valid_until: float
    moving: bool
    velocity: np.ndarray | None = None
    acceleration: np.ndarray | None = None
    angular: tuple | None = None
    jerk: np.ndarray | None = None
    observed_at: float | None = None  # original exposure when stamp denotes a forecast epoch

    def __post_init__(self):
        if (not self.source or self.revision < 0 or not np.isfinite([self.stamp, self.valid_until]).all()
                or (self.observed_at is not None and not -np.inf < self.observed_at <= self.stamp)
                or self.valid_until < self.stamp):
            raise ValueError('无效的目标来源、版本或有效期')
        pose = normalized_pose(self.pose)
        pose.setflags(write=False)
        object.__setattr__(self, 'pose', pose)
        for name in ('velocity', 'acceleration', 'jerk'):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, _snapshot(value))
        if self.angular is not None:
            omega, alpha = self.angular
            object.__setattr__(self, 'angular', (_snapshot(omega), _snapshot(alpha)))

    @property
    def position(self):
        return self.pose[:3]

    @property
    def normal(self):
        return Rotation.from_quat(self.pose[3:]).as_matrix()[:, 2]

    def check(self, now, previous=None):
        if not self.stamp <= now <= self.valid_until:
            raise ValueError('目标过期或时间超前')
        if previous is not None and (self.source != previous.source or self.revision < previous.revision
                                     or self.stamp < previous.stamp):
            raise ValueError('目标来源改变或版本倒退')
        if previous is not None and previous.observed_at is not None:
            if (self.observed_at is None or self.observed_at < previous.observed_at
                    or (self.revision > previous.revision and self.observed_at == previous.observed_at)
                    or (self.revision == previous.revision and
                        (self.observed_at != previous.observed_at or self.valid_until > previous.valid_until))):
                raise ValueError('观测倒退或旧帧续期')


def _snapshot(value):
    result = vector(value, 3).copy()
    result.setflags(write=False)
    return result
