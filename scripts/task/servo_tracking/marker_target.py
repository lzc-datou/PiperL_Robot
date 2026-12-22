"""Manual target in base_link. Only the two tool-local rings can change its normal."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.servo.geometry import cross3
from scripts.task.common.servo.kinematics import normalized_pose
from scripts.task.common.servo.motion import MetricMotion
from scripts.task.common.servo.target import TrackingTarget
from scripts.task.common.servo.task_priority import swing_target


def manual_pose(previous, proposed, control):
    previous, proposed = normalized_pose(previous), normalized_pose(proposed)
    if control in ('move_free', 'move_x', 'move_y', 'move_z'):
        return np.concatenate((proposed[:3], previous[3:]))
    if control in ('rotate_x', 'rotate_y'):
        proposed = np.concatenate((previous[:3], proposed[3:]))
    elif control:
        raise ValueError('五维目标只接受平移和两轴调向')
    # An unnamed, programmatic sample may update point and normal together.
    return swing_target(proposed, previous)


@dataclass(frozen=True)
class _Sample:
    pose: np.ndarray
    center: np.ndarray
    normal: np.ndarray


class MarkerMotion:
    """Fit only new, approved drag samples. Never extrapolate a released handle."""

    def __init__(self, length=.15, hold=.06):
        self.metric = MetricMotion(length)
        self.metric.fast_preview = self.metric.axis_limits = True
        self.metric.set_speed_scale(1.)
        self.hold = hold
        self.last = None

    def update(self, pose, stamp, revision, dragging):
        pose = normalized_pose(pose)
        raw = TrackingTarget(pose, stamp, 'marker', revision, stamp+self.hold, dragging)
        if self.last is not None:
            raw.check(stamp, self.last)
        if not dragging:
            self.metric.reset()
            self.last = raw
            return raw
        # Convert tilt to metres for the shared fit. The handle itself is the TCP.
        normal = raw.normal
        sample = _Sample(pose, pose[:3]+self.metric.distance*normal, normal)
        fit = self.metric.update(stamp, sample)
        axis = cross3(normal, fit.normal)
        size = np.linalg.norm(axis)
        tilt = Rotation.from_rotvec(axis*np.arctan2(size, normal @ fit.normal)/max(size, 1e-12))
        fitted = np.concatenate((fit.pose[:3], (tilt*Rotation.from_quat(pose[3:])).as_quat()))
        v, a, omega, alpha = self.metric.rates
        self.last = TrackingTarget(fitted, stamp, 'marker', revision, raw.valid_until,
                                   True, v, a, (omega, alpha), self.metric.jerk)
        return self.last
