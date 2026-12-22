"""One causal five-axis feedback and constrained joint solve, with optional observation constraints."""
import numpy as np

from .executor import DT, HZ, UNIT, IdealPositionExecutor
from .feedback import ExposureController, target_feedback
from .geometry import matrix
from .qp import FiveAxisQP
from .roll_relief import RollRelief
from .target import TrackingTarget
from .velocity import stopping_envelope, tracking_step


class FiveAxisController:
    """Input is a validated target. The solver has no camera, mouse or scene clock."""

    def __init__(self, config, model, probe, bounds, reserve, *, gain=10., center_hold=True):
        if config['rate'] != HZ or config['control']['tracking_response_s'] != 0.:
            raise ValueError('理想位置执行需要 200 Hz 和零执行延迟')
        self.config, self.model, self.probe = config, model, probe
        self.bounds, self.reserve, self.center_hold = bounds, reserve, center_hold
        self.controller = ExposureController(config['control'], nominal_period=DT)
        self.controller.prediction_gain = gain
        self.controller.fast_preview = self.controller.axis_limits = True
        self.qp, self.relief = FiveAxisQP(), RollRelief()
        self.qp.axis_limits = True
        self.executor = IdealPositionExecutor(config, model, reserve)
        self.previous_target = None
        self.previous_tick = None
        self.sparse = False

    def step(self, q, target: TrackingTarget, now, *, view_constraint=None, roll_reference=None,
             received_time=None):
        target.check(now, self.previous_target)
        # A repeated sample, release or input gap retires synchronous execution.
        # Use a jerk-aware stop for the rest of this interactive session.
        # A sampled camera may forecast here or inside ExposureController. Its
        # exposure cadence is independent of the ideal executor's tick cadence.
        sampled = target.observed_at is not None
        if (not target.moving or (not sampled and now-target.stamp > DT/2)
                or (self.previous_tick is not None and now-self.previous_tick > 1.5*DT)
                or (not sampled and self.previous_target is not None
                    and target.stamp-self.previous_target.stamp > 1.5*DT)):
            self.sparse = True
        self.previous_tick = now
        self.previous_target = target
        actual = self.model.pose(q)
        be = matrix(actual)
        twist = target_feedback(self.controller, target, actual, now, 1., actual_time=now,
                                received_time=target.stamp if received_time is None else received_time,
                                center_period=DT if self.center_hold else 0.)
        # No pending moves. Recheck realized stopping distance after quantization.
        envelope = stopping_envelope(q, self.model, self.config, j4_reserve=self.reserve)
        clearance = self.probe.sample(q)
        self.qp.metrics = {}
        # At 200/30 Hz up to seven command intervals follow an exposure.
        # Keep some slew in reserve when the fitted derivative changes.
        self.qp.slew_budget = 7*UNIT/DT if sampled else np.inf
        self.qp.tilt_weight = .12 if sampled else .14
        if roll_reference is not None:
            self.qp.anchor = matrix(roll_reference)[:3, :3]
        previous = self.qp.previous.copy()
        velocity, _ = tracking_step(
            q, twist, self.model, self.config, 1., period=DT, envelope=envelope, report_ratio=False,
            moving_goal=(target.pose, self.controller.tracking_goal, self.controller.tracking_feedforward),
            normal_axis=be[:3, 2], priority=self.qp, relief=self.relief, clearance=clearance,
            view_constraint=view_constraint, workspace=None if self.bounds is None else (*self.bounds, actual[:3]))
        if self.qp.metrics.get('state') == 'brake':
            raise ValueError('QP 制动 ' + self.qp.metrics['reason'])
        command, issued, realized = self.executor.issue(
            q, velocity, previous, be, clearance, view_constraint, sparse=self.sparse, sampled=sampled)
        self.qp.previous = issued.copy()
        self.controller.accept_velocity(realized)
        return command
