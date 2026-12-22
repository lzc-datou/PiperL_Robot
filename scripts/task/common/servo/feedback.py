"""Single-time-base tracking for approved point and normal observations."""
import numpy as np
from scipy.spatial.transform import Rotation

from .cartesian_control import CartesianController
from .kinematics import capped, normalized_pose, vector
from .task_priority import normal_error
from .target import TrackingTarget


def target_feedback(controller, target: TrackingTarget, actual, now, scale, *, center_period=0., **options):
    """Use the same observation, time and derivatives for all feedback terms."""
    target.check(now)
    reference = target.pose.copy()
    if target.moving and target.velocity is not None and center_period:
        # Centre the commanded position over its following hold interval.
        reference[:3] -= .5*center_period*target.velocity
    if target.jerk is not None:
        options['measured_target_jerk'] = target.jerk
    if target.observed_at is not None:
        options['observed_at'] = target.observed_at
    return controller.update(reference, actual, now, target.stamp, scale, feedforward_active=target.moving,
                             measured_target_velocity=target.velocity, measured_target_acceleration=target.acceleration,
                             measured_rotation_motion=target.angular, **options)


def coordinated_brake(reference, measured, error, budgets, response, acceleration=None, position_gain=5.):
    """Bound catch-up using the relative stopping distance in each task."""
    correction = np.zeros(6)
    scale = 1.
    for part, budget, gain in ((slice(0, 3), budgets[0], position_gain), (slice(3, 6), budgets[1], 4.)):
        displacement = error[part]
        relative = measured[part]-reference[part]
        residual = displacement-response*relative
        distance = np.linalg.norm(residual)
        if budget <= 0.:
            return np.zeros(6)
        # d = v*tau + v²/(2*a). The slower channel sets the common
        # catch-up factor, without attenuating the measured target motion.
        if acceleration is not None:
            budget = max(0., budget-np.linalg.norm(acceleration[part]))
        limit = np.sqrt((budget*response)**2+2*budget*distance)-budget*response
        correction[part] = gain*residual
        if distance > 1e-9:
            scale = min(scale, limit/(gain*distance), .12*budget/(gain*distance))
    return reference+scale*correction


class ExposureController(CartesianController):
    """One prediction to feedback time, one velocity lead for the actuator."""

    def __init__(self, config, *, nominal_period=None):
        super().__init__(config)
        self.prediction_gain = None
        self.fast_preview = self.axis_limits = False
        self.nominal_period = nominal_period
        self.protect_reversals = nominal_period is not None

    def reset(self):
        super().reset()
        self.overload = self.overload_span = 0.
        self._accel_sample = None
        self._previous_slope = self._turn_slope = None

    def _turn_preview(self, stamp, velocity, acceleration, lead, budget):
        """Forecast a bend only after two coherent changes on distinct exposures."""
        if self._accel_sample is None or stamp != self._accel_sample[0]:
            prior = self._accel_sample
            self._accel_sample = stamp, acceleration.copy()
            self._turn_slope = None
            if prior is None or not .015 <= stamp-prior[0] <= .080:
                self._previous_slope = None
            else:
                slope = (acceleration-prior[1])/(stamp-prior[0])
                old = self._previous_slope
                self._previous_slope = slope
                if old is not None and slope @ old > .75*np.linalg.norm(slope)*np.linalg.norm(old):
                    self._turn_slope = .5*(old+slope)
                    self._slope_period = stamp-prior[0]
        trend = self._turn_slope
        if trend is None or trend @ velocity >= 0. or np.linalg.norm(velocity) < .02:
            return np.zeros(3)
        # A correction can only reduce the velocity along the measured
        # direction. Never introduce a lateral kick or reverse the feedforward.
        unit = velocity/np.linalg.norm(velocity)
        # Finite-difference slopes are centred behind the latest exposure.
        # Include at most one more sample interval of lag in the preview.
        lag = min(.04, self._slope_period)
        return unit*max(lead*(.5*lead+lag)*(unit @ trend), -.12*budget*lead,
                        -max(0., (velocity+lead*acceleration) @ unit))

    def accept_velocity(self, realized):
        # Slew from the jog actually issued. A saturated wrist must not leave
        # an increasingly unattainable angular rate in the next control tick.
        self._last_output = vector(realized, 6).copy()
        if self.prediction_gain and self._command_history:
            stamp, _ = self._command_history[-1]
            self._command_history[-1] = stamp, self._last_output.copy()

    def pending_displacement(self, now, horizon):
        # Integrate the achieved QP twists still in flight using their actual
        # sample durations. Never bridge a reset or extrapolate missing history.
        start, end = now-horizon, now
        displacement = np.zeros(6)
        for stamp, twist in reversed(self._command_history):
            if stamp >= end or end-stamp > self.config['max_dt']:
                return None
            displacement += (end-max(start, stamp))*twist
            if stamp <= start:
                return displacement
            end = stamp
        return None

    def update(self, target_pose7, actual_pose7, now, target_time, speed_scale,
               feedforward_active=True, *, actual_time=None, received_time=None,
               measured_target_velocity=None, measured_target_acceleration=None, measured_target_jerk=None,
               measured_rotation_motion=None, measured_target_speed_limit=None,
               feedback_age_s=0., prediction_trim_s=0., limit_pursuit=False,
               static_valid_until=None, motion_preview=None, observed_at=None):
        if not feedforward_active or measured_target_velocity is None:
            # Reacquisition, a frozen pose and a nearby IK step have no
            # transferable visual velocity. Use the stationary controller.
            self.overload = self.overload_span = 0.
            self._accel_sample = self._previous_slope = self._turn_slope = None
            return super().update(target_pose7, actual_pose7, now, target_time, speed_scale,
                                  False, actual_time=actual_time, received_time=received_time)
        cfg = self.config
        age = now-target_time
        if (not np.isfinite([age, now, feedback_age_s, speed_scale]).all()
                or not 0 <= speed_scale <= 1 or age < 0. or feedback_age_s < 0.):
            raise ValueError('视觉跟踪时间或速度倍率无效')
        if self._last_now is not None and not 0 < now-self._last_now <= cfg['max_dt']:
            self.reset()
        dt = cfg['min_dt'] if self._last_now is None else max(now-self._last_now, cfg['min_dt'])
        if self._last_now is None and self.nominal_period is not None:
            dt = self.nominal_period
        actual = normalized_pose(actual_pose7)
        target = normalized_pose(target_pose7).copy()
        self._observe_motion(actual, actual_time, now)
        # Fade the entire moving command on delayed updates. Multiplying
        # displacement alone by freshness makes an old goal move backwards.
        hold, expiry = cfg['feedforward_hold_time'], cfg['feedforward_validity']
        # A frame already extrapolated to now has zero residual lead. Freshness
        # still belongs to the original exposure and cannot be renewed per tick.
        exposure = target_time if observed_at is None else observed_at
        transport = 0. if received_time is None else np.clip(received_time-exposure, 0., hold)
        freshness = np.clip((expiry+transport-(now-exposure))/max(expiry-hold, 1e-6), 0., 1.)
        self._target_freshness = float(freshness)
        v = vector(measured_target_velocity, 3)
        a = np.zeros(3) if measured_target_acceleration is None else vector(measured_target_acceleration, 3)
        omega = alpha = np.zeros(3)
        if measured_rotation_motion is not None:
            omega, alpha = (vector(value, 3) for value in measured_rotation_motion)
        h = np.clip(age-feedback_age_s, 0., expiry)
        lead = min(age, expiry)+cfg['tracking_response_s']
        cap = speed_scale*cfg['linear_speed']
        if measured_target_speed_limit is not None:
            cap = min(cap, measured_target_speed_limit)
        spin = speed_scale*cfg['angular_speed']
        if self.axis_limits and speed_scale > 0.:
            # Sim-only ablation. The QP and Guard still enforce per-joint bounds.
            cap = spin = np.inf
        # A fast tilt moves the standoff point much farther than the board
        # centre. When *both* estimates show persistent overload, reserve a
        # fraction of the acceleration for reversing instead of accumulating
        # position error into a large velocity demand in the old direction.
        linear_budget = cfg['linear_acceleration']*speed_scale
        angular_budget = cfg['angular_acceleration']*speed_scale
        overloaded = (self.protect_reversals and not self.axis_limits and spin > 0 and
                      ((np.linalg.norm(a) > 1.2*linear_budget and np.linalg.norm(alpha) > 1.2*angular_budget)
                       or (np.linalg.norm(v) > .72*cap and np.linalg.norm(omega) > .54*spin)))
        if overloaded:
            self.overload = min(1., self.overload+dt/.040)
        else:
            self.overload = max(0., self.overload-dt/1.5)
        self.overload_span = min(.6, self.overload_span+dt) if self.overload else 0.
        a_obs, alpha_obs = a, alpha
        a = capped(a, linear_budget)
        alpha = capped(alpha, cfg['angular_acceleration']*speed_scale)
        # Integrate a bounded cubic forecast at the feedback and actuation
        # timestamps. Neither forecast increases the lifetime of a sample.
        jerk = None
        if measured_target_jerk is not None and not self.overload and freshness == 1.:
            jerk = capped(vector(measured_target_jerk, 3), 3. if self.fast_preview else .35)
        position_accel = a if jerk is None else capped(a+(h/3.)*jerk, linear_budget)
        target[:3] += h*capped(v+.5*h*position_accel, cap)
        turn = h*capped(omega+.5*h*alpha, spin)
        target[3:] = (Rotation.from_rotvec(turn)*Rotation.from_quat(target[3:])).as_quat()
        self.tracking_goal = target
        axis = Rotation.from_quat(actual[3:]).as_matrix()[:, 2]
        error = np.concatenate((target[:3]-actual[:3], normal_error(target, actual)))
        preview = np.zeros(3)
        if jerk is not None:
            preview = lead*(capped(a+.5*lead*jerk, linear_budget)-a)
            self._accel_sample = self._previous_slope = self._turn_slope = None
        elif self.protect_reversals and measured_target_acceleration is not None and freshness == 1. and not self.overload:
            preview = self._turn_preview(target_time, v, a, lead, linear_budget)
        else:
            self._accel_sample = self._previous_slope = self._turn_slope = None
        reference = np.concatenate((capped(v+lead*a+preview, cap), capped(omega+lead*alpha, spin)))
        reference[3:] -= axis*(axis @ reference[3:])
        if self.overload:
            # Retain the measured work point and all actuator limits. Bound
            # the time needed to stop the requested velocity on either axis.
            # Scale the slope as well as peak speed. A hard clip alone
            # retains the high acceleration at the next zero crossing.
            stop_time = .08+.30*self.overload_span
            future = np.r_[capped(.40*(v+(lead+.095)*a_obs), min(cap, stop_time*linear_budget)),
                           capped(.19*(omega+(lead+.09)*alpha_obs), min(spin, .20*angular_budget))]
            future[3:] -= axis*(axis @ future[3:])
            reference += self.overload*(future-reference)
        self.tracking_feedforward = freshness*reference
        gains = cfg['gains']['feedforward_p']
        # Prediction replaces nominal feedback when its history is valid.
        # Compute just the selected branch, including on the zero-latency grid.
        gain = self.prediction_gain
        forecast = pending = None
        if gain and not self.overload and self._motion_valid:
            horizon = cfg['tracking_response_s'] + feedback_age_s
            pending = self.pending_displacement(now, horizon)
        if pending is None:
            command = reference+error*np.repeat([gains['position_gain'], gains['orientation_gain']], 3)
            if self._motion_valid:
                command += cfg['relative_velocity_gain']*(reference-self._measured_velocity)
                if self.protect_reversals and not self.overload:
                    # Compare the measured TCP speed with the target at the
                    # same effective time, not the actuator's future reference.
                    delay = cfg['measured_velocity_filter_time_constant']
                    relative = capped(v+(h-delay)*a, cap)-self._measured_velocity[:3]
                    # Predict the residual at actuation, with a bounded correction.
                    residual = error[:3]+cfg['tracking_response_s']*relative
                    command[:3] += capped(.5*gains['position_gain']*residual, .05*linear_budget)
            command[3:] -= axis*(axis @ command[3:])
            if getattr(self, 'depth_trend', False) and measured_rotation_motion is not None:
                # Blend damped pose feedback with measured target rates.
                measured = self._measured_velocity if self._motion_valid else reference
                command = coordinated_brake(reference, measured, error,
                                            (linear_budget, angular_budget), cfg['tracking_response_s'], np.r_[a, alpha],
                                            position_gain=8. if getattr(self, 'square_motion', False) else 5.)
                command[3:] -= axis*(axis @ command[3:])
            elif np.any(omega) or np.any(alpha):
                # Limit the acceleration time spent recovering tilt. This keeps
                # the delayed error term from driving the next reversal.
                recovery = .10*cfg['angular_acceleration']*speed_scale
                command[3:] = reference[3:]+capped(command[3:]-reference[3:], recovery)
            if self.overload:
                correction = command-reference
                # Allow sustained bias to decay even while the reference is
                # acceleration-limited. Cap the *gain* before the recovery speed
                # so a small reversal error doesn't immediately spend the cap.
                recovery = np.r_[capped(.16*correction[:3], .20*linear_budget),
                                 capped(.35*correction[3:], .04*angular_budget)]
                weight = 1.-(1.-self.overload)**3
                command += weight*(recovery-correction)
                command[:3] += weight*(capped(command[:3], stop_time*linear_budget)-command[:3])
        else:
            if (motion_preview is not None and self.axis_limits
                    and speed_scale > 0. and freshness == 1. and age <= expiry):
                forecast = motion_preview.at(lead)
            if forecast is not None:
                # Match the predicted work point and normal to the in-flight
                # TCP at actuation. Keep the original feedback-time braking goal.
                point, normal, linear, angular = forecast
                reference = np.r_[linear, angular-axis*(axis @ angular)]
                self.tracking_feedforward = reference.copy()
                predicted_axis = Rotation.from_rotvec(pending[3:]).apply(axis)
                command = reference + np.r_[gain*(point-actual[:3]-pending[:3]),
                                             gains['orientation_gain']*np.cross(predicted_axis, normal)]
                command[3:] -= axis*(axis @ command[3:])
            elif horizon == 0.:
                # No displacement in flight. Both errors already refer to now.
                command = reference + np.concatenate((gain*error[:3], gains['orientation_gain']*error[3:]))
                command[3:] -= axis*(axis @ command[3:])
            else:
                # Align both residuals at expected execution. Use the actual
                # exposure age only within the original prediction deadline.
                future = error - pending + horizon*np.r_[v+(h+.5*horizon)*a,
                                                         omega+(h+.5*horizon)*alpha]
                if jerk is not None:
                    duration = h+horizon
                    projected = capped(a+(duration/3.)*jerk, linear_budget)
                    future[:3] += .5*(duration**2*(projected-a)-h**2*(position_accel-a))
                command = reference + np.r_[gain*future[:3], gains['orientation_gain']*future[3:]]
                command[3:] -= axis*(axis @ command[3:])
        if self.fast_preview and not self.overload and forecast is None:
            # At a tight bend, chasing a lagging sample at full gain spends
            # the next reversal's acceleration budget. Limit only catch-up,
            # leaving measured motion and the downstream constraints intact.
            for block, budget, slope in ((slice(3), linear_budget, a), (slice(3, 6), angular_budget, alpha)):
                reserve = max(.15*budget, budget-np.linalg.norm(slope))
                correction = command[block]-reference[block]
                limit = .075*reserve
                if block.start == 3 and getattr(self, 'delayed_normal_recovery', False):
                    # In the asynchronous ideal plant, repeated saturated tilt
                    # predictions can otherwise leave virtually no correction.
                    # Do not change any joint-space or visibility constraints.
                    limit = .12*budget
                command[block] = reference[block]+capped(correction, limit)
        # Decay motion prediction independently of feedback on a verified stationary pose.
        # A missing frame must never extend the observation deadline.
        feedback_weight = freshness
        if (static_valid_until is not None and not np.any(v) and not np.any(omega)
                and not np.any(a) and not np.any(alpha)):
            feedback_weight = float(np.clip((static_valid_until-now)/max(expiry-hold, 1e-6), 0., 1.))
        self.desired_twist = freshness*reference + feedback_weight*(command-reference)
        # Axial spin is a separate QP variable. Do not spend the normal
        # slew budget trying to cancel roll introduced by that variable.
        self._last_output[3:] -= axis*(axis @ self._last_output[3:])
        output = (self.desired_twist.copy() if self.axis_limits and speed_scale > 0.
                  else self._limit(self.desired_twist, dt, speed_scale))
        if not np.isfinite(output).all():
            raise ValueError('视觉控制输出无效')
        self.motion_diagnostics = dict(turn_trim_mps=float(np.linalg.norm(preview)),
            overload=self.overload, freshness=float(freshness), feedback_weight=float(feedback_weight), prediction_age_s=age,
            linear_limited=bool(np.linalg.norm(output[:3]-self.desired_twist[:3]) > 1e-6),
            angular_limited=bool(np.linalg.norm(output[3:]-self.desired_twist[3:]) > 1e-6))
        if motion_preview is not None:
            self.motion_diagnostics['motion_preview'] = forecast is not None
        self._last_now, self._last_output = now, output.copy()
        self._command_history.append((now, output.copy()))
        return output
