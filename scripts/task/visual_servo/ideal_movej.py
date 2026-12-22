"""Current relative camera observation to the shared 200 Hz five-axis controller."""
import numpy as np

from scripts.task.common.servo.controller import FiveAxisController
from scripts.task.common.servo.executor import DT, HZ, UNIT, PositionSteps
from scripts.task.common.servo.target import TrackingTarget
from .geometry import TargetContinuity, TargetGeometry, matrix
from .frame_motion import FrameMotion
from scripts.task.common.servo.motion import MetricMotion
from scipy.spatial.transform import Rotation


class SampledMetric(FrameMotion):
    """Use the same exposure gates and view model, with the original metric estimator."""

    def __init__(self, visual, period):
        super().__init__(visual, period, 'hold')
        self.metric = MetricMotion(self.distance)
        self.metric.set_speed_scale(1.)
        self.metric.axis_limits = True  # Both estimators use the ideal controller's limits.

    def clear(self):
        super().clear()
        self.metric.reset()

    def accept(self, goal, stamp, now):
        self._observe(goal, stamp, now)
        measured = self.metric.update(stamp, goal)
        # MetricMotion returns a filtered normal. Align tool Z without adding roll.
        axis = np.cross(goal.normal, measured.normal)
        angle = np.arctan2(np.linalg.norm(axis), goal.normal @ measured.normal)
        swing = Rotation.from_rotvec(axis*angle/max(1.e-12, np.linalg.norm(axis)))
        pose = measured.pose.copy()
        pose[3:] = (swing*Rotation.from_quat(goal.pose[3:])).as_quat()
        self.corners = swing.apply(goal.corners-goal.center)+measured.center
        v, a, angular = self.metric.feedforward(self.cfg)
        # Keep the exposure epoch: ExposureController owns this path's sole extrapolation.
        self.target = TrackingTarget(pose, stamp, 'camera', self.revision, stamp+self.validity,
                                     True, v, a, angular, self.metric.jerk, observed_at=stamp)

    def predict(self, now):
        if not self.history:
            raise ValueError('尚无有效观测')
        self.target.check(now)
        return self.target, self.corners


class IdealMoveJ:
    """Vision adapter. Estimation and camera geometry do not enter the actuator."""

    def __init__(self, visual, config, ec, model, probe, view, *, center_hold=True):
        self.config, self.model, self.probe, self.view = config, model, probe, view
        self.visual = visual
        self.geometry = TargetGeometry(visual, ec)
        self.continuity = TargetContinuity(visual)
        metric = self.continuity.metric
        metric.set_speed_scale(1.)
        metric.fast_preview = metric.axis_limits = True
        self.bounds = (None if visual['workspace_min_m'] is None else
                       (np.array(visual['workspace_min_m']), np.array(visual['workspace_max_m'])))
        self.control = FiveAxisController(config, model, probe, self.bounds,
            np.deg2rad(visual['j4_brake_reserve_deg']), gain=visual['metric_prediction_gain'],
            center_hold=center_hold)
        self.tick = 0

    def step(self, q, sample):
        stamp = 1.+self.tick*DT
        self.tick += 1
        be = matrix(self.model.pose(q))
        goal = self.continuity.update(self.geometry.measure(be, sample), stamp)
        if goal is None:
            raise ValueError('目标跳变')
        metric = self.continuity.metric
        v, a, angular = metric.feedforward(self.visual) if metric.rates is not None else (None, None, None)
        jerk = None if metric.jerk is None else self.visual['feedforward_gain']*metric.jerk
        target = TrackingTarget(goal.pose, stamp, 'camera', self.tick, stamp+DT, True, v, a, angular, jerk)
        return self.control.step(q, target, stamp, view_constraint=(self.view, goal.corners))
