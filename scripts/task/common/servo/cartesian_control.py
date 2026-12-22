"""ROS-independent verified-pose controller; output is base-frame TCP twist.

Inputs are pose7 [x,y,z,qx,qy,qz,qw] in metres and monotonic seconds.
Output [vx,vy,vz,wx,wy,wz] is in m/s and rad/s about the TCP, expressed in
base_link. This module neither solves IK nor generates joint trajectories.
"""
from copy import deepcopy
from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Sequence

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


TRACKING_MODES = ('mit_tracking', 'movej_tracking')
ALGORITHMS = ('p', 'pi', 'pd', 'feedforward_p', 'feedforward_pd')


@dataclass(frozen=True)
class ExecutionFeedback:
    """Timestamp-aligned downstream capability, never a guessed delay error.

    stamp is the execution-side monotonic receive time. command_time identifies
    the original controller update; requested_twist must match that output.
    effective_twist is its post-limit command, or an explicitly time-aligned
    measured TCP twist. All twists are base_link/TCP [m/s, rad/s]. limited must
    explicitly distinguish linear/angular saturation. A measured velocity lag
    alone is NOT evidence of saturation: the caller must qualify limited.
    """
    stamp: float
    command_time: float
    requested_twist: Sequence[float]
    limited: tuple[bool, bool]
    effective_twist: Sequence[float] | None = None
    source: str = 'command'
    valid: bool = True


def _gains(p, i=0., d=0.):
    return dict(position_gain=p, orientation_gain=p,
                position_i_gain=i, orientation_i_gain=i,
                position_d_gain=d, orientation_d_gain=d)


DEFAULT_CONFIG = dict(
    acceleration_feedforward=False, independent_braking=False, hierarchical_ik=False,
    adaptive_estimator=False, position_normal=False, nullspace=False,
    mit_kp=None, mit_kd=None, mit_following_error_rad=.10, algorithm='feedforward_p', joint_command_mode='position', joint_jerk_limit=None, linear_speed=.30, angular_speed=1.50,
    position_tolerance=.001, orientation_tolerance=.01,
    velocity_filter_time_constant=.04, derivative_filter_time_constant=.04, velocity_lookahead_s=0.,
    linear_braking_distance=.009, angular_braking_distance=.04,
    tracking_response_s=0., relative_velocity_gain=0.,
    feedforward_hold_time=.04, feedforward_validity=.10,
    integral_position_limit=.05, integral_orientation_limit=.20,
    execution_feedback_timeout=.10, execution_command_timeout=.50,
    observer_stable_window=.16, observer_saturation_window=.08,
    observer_linear_noise=.005, observer_angular_noise=.025, observer_relative_noise=.10,
    antiwindup_tracking_time_constant=.20, antiwindup_mode='clamped_tracking',
    settling_linear_prediction_time=.18, settling_angular_prediction_time=.18,
    measured_velocity_filter_time_constant=.03, measured_velocity_timeout=.10,
    hold_linear_velocity_tolerance=.003, hold_angular_velocity_tolerance=.02,
    directional_tracking_limit=False, attitude_backstepping=False, attitude_lookahead_s=0., backstepping_k1=5., backstepping_k2=25.,
    attitude_response_s=.05, target_acceleration_gain=0., target_lead_s=0.,
    linear_acceleration=None, angular_acceleration=None,
    min_dt=.001, max_dt=.10,
    gains=dict(p=_gains(2.), pi=_gains(2., i=.8), pd=_gains(2., d=.08),
               feedforward_p=_gains(4.), feedforward_pd=_gains(4., d=.08)))


def _number(value, name, minimum=0., positive=False):
    if (isinstance(value, (bool, np.bool_)) or
            not isinstance(value, (int, float, np.integer, np.floating)) or
            not math.isfinite(value) or value < minimum or (positive and value == minimum)):
        raise ValueError(f'{name} must be a finite number ' + ('>' if positive else '>=') + f' {minimum}')
    return float(value)


def validate_control_config(config):
    """Return a complete independent configuration, rejecting typo/NaN settings."""
    if not isinstance(config, dict):
        raise ValueError('Cartesian control configuration must be a mapping')
    unknown = set(config)-set(DEFAULT_CONFIG)
    if unknown:
        raise ValueError('Unknown Cartesian control settings: '+', '.join(sorted(map(str, unknown))))
    result = deepcopy(DEFAULT_CONFIG)
    for key, value in config.items():
        if key != 'gains':
            result[key] = deepcopy(value)
    for flag in ('acceleration_feedforward', 'independent_braking', 'hierarchical_ik',
                 'adaptive_estimator', 'position_normal', 'nullspace'):
        if type(result[flag]) is not bool:
            raise ValueError(f'{flag} must be boolean')
        if result[flag] and (result['joint_command_mode'] not in TRACKING_MODES or result['algorithm'] != 'feedforward_p'):
            raise ValueError(f'{flag} requires tracking feedforward_p')
    if result['nullspace'] and not (result['position_normal'] and result['hierarchical_ik']):
        raise ValueError('Null-space relief requires hierarchical position-normal tracking')
    if result['joint_command_mode'] not in ('position', *TRACKING_MODES):
        raise ValueError('joint_command_mode must be position, mit_tracking or movej_tracking')
    if (result['joint_command_mode'] in TRACKING_MODES) != (result['joint_jerk_limit'] is not None):
        raise ValueError('continuous tracking requires joint_jerk_limit; position mode does not consume it')
    for key, upper in (('mit_kp', 500.), ('mit_kd', 5.)):
        gains = result[key]
        if gains is not None:
            if not isinstance(gains, list) or len(gains) != 6:
                raise ValueError(f'{key} requires six joint gains')
            result[key] = [_number(x, key, positive=True) for x in gains]
            if max(result[key]) > upper:
                raise ValueError(f'{key} exceeds firmware range')
    if result['joint_command_mode'] == 'movej_tracking' and result['mit_kp'] is not None:
        raise ValueError('MoveJ tracking does not use MIT gains')
    if (result['mit_kp'] is None) != (result['mit_kd'] is None):
        raise ValueError('mit_kp and mit_kd must be supplied together')
    result['mit_following_error_rad'] = _number(result['mit_following_error_rad'], 'mit_following_error_rad', positive=True)
    if result['algorithm'] not in ALGORITHMS:
        raise ValueError('Unknown Cartesian control algorithm')
    if result['antiwindup_mode'] not in ('tracking', 'clamped_tracking'):
        raise ValueError('antiwindup_mode must be tracking or clamped_tracking')
    if not isinstance(result['attitude_backstepping'], bool):
        raise ValueError('attitude_backstepping must be boolean')
    for key in ('backstepping_k1', 'backstepping_k2', 'attitude_response_s'):
        result[key] = _number(result[key], key, positive=True)
    if not isinstance(result['directional_tracking_limit'], bool):
        raise ValueError('directional_tracking_limit must be boolean')
    result['attitude_lookahead_s'] = _number(result['attitude_lookahead_s'], 'attitude_lookahead_s')
    for key in ('target_acceleration_gain', 'target_lead_s'):
        result[key] = _number(result[key], key)
    supplied = config.get('gains', {})
    if not isinstance(supplied, dict) or set(supplied)-set(ALGORITHMS):
        raise ValueError('gains must contain known algorithms only')
    for algorithm, values in supplied.items():
        if not isinstance(values, dict) or set(values)-set(result['gains'][algorithm]):
            raise ValueError(f'Invalid gains for {algorithm}')
        result['gains'][algorithm].update(values)
    for algorithm, gains in result['gains'].items():
        for key, value in gains.items():
            gains[key] = _number(value, f'gains.{algorithm}.{key}',
                                 positive=key in ('position_gain', 'orientation_gain'))
    for key in ('linear_braking_distance', 'angular_braking_distance', 'linear_speed', 'angular_speed', 'integral_position_limit',
                'integral_orientation_limit', 'min_dt', 'max_dt', 'feedforward_validity',
                'execution_feedback_timeout', 'execution_command_timeout', 'antiwindup_tracking_time_constant',
                'observer_stable_window', 'observer_saturation_window', 'observer_linear_noise',
                'observer_angular_noise', 'observer_relative_noise',
                'measured_velocity_timeout', 'hold_linear_velocity_tolerance', 'hold_angular_velocity_tolerance'):
        result[key] = _number(result[key], key, positive=True)
    for key in ('position_tolerance', 'orientation_tolerance',
                'velocity_filter_time_constant', 'derivative_filter_time_constant', 'feedforward_hold_time',
                'settling_linear_prediction_time', 'settling_angular_prediction_time',
                'measured_velocity_filter_time_constant'):
        result[key] = _number(result[key], key)
    horizon = _number(result['velocity_lookahead_s'], 'velocity_lookahead_s')
    if horizon > .25:
        raise ValueError('velocity_lookahead_s must be <= 0.25s')
    for key, maximum in (('tracking_response_s', .1), ('relative_velocity_gain', 1.)):
        result[key] = _number(result[key], key)
        if result[key] > maximum:
            raise ValueError(f'{key} must be <= {maximum}')
    if not result['feedforward_hold_time'] < result['feedforward_validity'] <= .10:
        raise ValueError('feedforward_hold_time must be below feedforward_validity <= 0.1s')
    if result['min_dt'] > result['max_dt']:
        raise ValueError('min_dt must not exceed max_dt')
    if result['orientation_tolerance'] > math.pi:
        raise ValueError('orientation_tolerance must not exceed pi')
    if result['execution_command_timeout'] < result['execution_feedback_timeout']:
        raise ValueError('execution_command_timeout must cover execution_feedback_timeout')
    if result['observer_stable_window'] < result['execution_feedback_timeout']:
        raise ValueError('observer_stable_window must cover execution_feedback_timeout')
    if result['observer_saturation_window'] > result['execution_feedback_timeout']:
        raise ValueError('observer_saturation_window must not exceed execution_feedback_timeout')
    for key in ('linear_acceleration', 'angular_acceleration', 'joint_jerk_limit'):
        if result[key] is not None:
            result[key] = _number(result[key], key, positive=True)
    return result


def load_control_config(path=None):
    path = Path(path) if path is not None else Path(__file__).resolve().parents[2]/'servo_tracking/config/control.yaml'
    config = yaml.safe_load(path.read_text())
    # Older session snapshots serialized every default, even for ordinary PI
    # and velocity tracking. Only translate snapshots with the feature disabled.
    if isinstance(config, dict) and config.get('position_mpc') is False and config.get('paper_pose_ik', False) is False:
        for key in ('position_mpc', 'paper_pose_ik', 'mpc_steps', 'mpc_step_s', 'mpc_position_weight',
                    'mpc_velocity_weight', 'mpc_acceleration_weight', 'mpc_acceleration_limit', 'mpc_lookahead_s'):
            config.pop(key, None)
        if 'mpc_response_s' in config:
            config.setdefault('attitude_response_s', config.pop('mpc_response_s'))
    return validate_control_config(config)


def _pose(value):
    try:
        pose = np.asarray(value, dtype=float).copy()
    except (TypeError, ValueError) as exc:
        raise ValueError('Pose must contain seven finite values') from exc
    if pose.shape != (7,) or not np.all(np.isfinite(pose)):
        raise ValueError('Pose must contain seven finite values')
    length = float(np.linalg.norm(pose[3:]))
    if not math.isfinite(length) or length < 1e-12:
        raise ValueError('Pose quaternion must be nonzero and finite')
    pose[3:] /= length
    return pose


def _cap(value, maximum):
    norm = float(np.linalg.norm(value))
    if not math.isfinite(norm):
        raise ValueError('Cartesian controller arithmetic overflow')
    return value * min(1., maximum/max(norm, 1e-15))


def allocate_acceleration(reference, feedback, maximum):
    """Largest fraction of feedback inside a spherical acceleration budget."""
    reference = _cap(reference, maximum)
    if np.linalg.norm(reference+feedback) <= maximum:
        return reference+feedback, 1.
    square = float(feedback @ feedback)
    if square < 1e-20:
        return reference, 0.
    cross = float(reference @ feedback)
    slack = max(0., maximum**2-reference @ reference)
    weight = float(np.clip((math.sqrt(cross**2+square*slack)-cross)/square, 0., 1.))
    return reference+weight*feedback, weight


def _alpha(dt, time_constant):
    return 1. if time_constant == 0. else -math.expm1(-dt/time_constant)


def backstepping_acceleration(target, actual, target_omega, actual_omega, k1, k2):
    """Eqs. 13–24. Input/output rates are spatial; the paper uses body rates."""
    vxyzs = (target.inv()*actual).as_quat(canonical=True)
    v, scalar = vxyzs[:3], vxyzs[3]
    wr = actual.inv().apply(actual_omega)
    wt = target.inv().apply(target_omega)
    v_dot = .5*(scalar*(wr-wt) + np.cross(v, wr+wt))
    z = wr + 2*k1*v - wt
    # Paper drops the noisy target body angular acceleration.
    return actual.apply(-k2*z - 2*k1*v_dot - .5*v)


class CartesianController:
    """Stateful P/PI/PD with optional filtered target-velocity feedforward.

    Feed only the most recent verified target. target_time is its original
    receipt time, not the IK completion time or the current control tick.
    Call reset after stop, target alignment, mode change or a control restart.
    """
    def __init__(self, config, *, smooth_marker=False):
        self.smooth_marker = smooth_marker
        self.config = validate_control_config(config)
        self.reset()

    def reset(self):
        self._last_now = self._target_time = None
        self._target_pose = None
        self._target_velocity = np.zeros(6)
        self._previous_interval_velocity = np.zeros(6)
        self._target_intervals = deque(maxlen=7)
        self.pressed_at = None
        self._stationary_press = False
        self._target_freshness = 0.
        self._pursuit_load = 0.
        self.motion_diagnostics = {}
        self._linear_accel = np.zeros(3)
        self.tracking_feedforward = np.zeros(6)
        self.tracking_goal = None
        self._target_acceleration = np.zeros(6)
        self._integral = np.zeros(6)
        self._derivative = np.zeros(6)
        self._previous_error = None
        self._previous_rotation_error = None
        self._last_output = np.zeros(6)
        self._command_history = deque(maxlen=512)
        self._session_start = None
        self._execution_stamp = self._execution_command_time = None
        self.antiwindup_state = 'waiting_feedback'
        self.antiwindup_limited = (False, False)
        self._actual_time = self._actual_pose = self._actual_received = None
        self._measured_velocity = np.zeros(6)
        self._motion_valid = False
        self.settling_braking = False

    def pause_updates(self):
        """Keep the integral but exclude time with no authorized tracking update."""
        self._last_now = self._previous_error = None

    def reset_angular_reference(self, orientation):
        """Retire the prior tilt reference without discarding translation control."""
        for state in (self._integral, self._derivative, self._last_output, self._target_velocity, self._target_acceleration):
            state[3:] = 0.
        if self._previous_error is not None:
            self._previous_error[3:] = 0.
            self._previous_rotation_error = Rotation.identity()
        if self._target_pose is not None:
            self._target_pose[3:] = orientation

    @property
    def measured_velocity(self):
        return self._measured_velocity.copy() if self._motion_valid else None

    @property
    def prediction_expired(self):
        return self._target_freshness == 0.

    @property
    def motion_settled(self):
        return bool(self._motion_valid and
            np.linalg.norm(self._measured_velocity[:3]) <= self.config['hold_linear_velocity_tolerance'] and
            np.linalg.norm(self._measured_velocity[3:]) <= self.config['hold_angular_velocity_tolerance'])

    def _observe_motion(self, actual, actual_time, now):
        """Estimate actual TCP velocity, never a derivative of the target.

        actual_time is the original measurement's source time. Only differences
        within that clock are used; it may be wall/ROS time, unlike ``now``.
        Repeating a source sample cannot create velocity or refresh its age.
        """
        self.settling_braking = False
        if actual_time is None:
            self._motion_valid = False
            return
        stamp = _number(actual_time, 'actual_time')
        if self._actual_time is not None and stamp < self._actual_time:
            self._actual_time = self._actual_pose = self._actual_received = None
            self._measured_velocity[:] = 0.
            self._motion_valid = False
        if self._actual_time is None:
            self._actual_time, self._actual_pose, self._actual_received = stamp, actual.copy(), now
        elif stamp > self._actual_time:
            dt = stamp-self._actual_time
            if dt > self.config['max_dt']:
                self._measured_velocity[:] = 0.
                self._motion_valid = False
            elif dt >= self.config['min_dt']:
                change = np.r_[actual[:3]-self._actual_pose[:3],
                    (Rotation.from_quat(actual[3:])*Rotation.from_quat(self._actual_pose[3:]).inv()).as_rotvec()]
                velocity = change/dt
                if not np.isfinite(velocity).all():
                    raise ValueError('Measured velocity arithmetic overflow')
                self._measured_velocity += _alpha(dt, self.config['measured_velocity_filter_time_constant'])*(velocity-self._measured_velocity)
                self._motion_valid = True
            else:
                # Accumulate very short intervals against the same anchor,
                # without allowing a slowly advancing source to renew old speed.
                if now-self._actual_received > self.config['measured_velocity_timeout']:
                    self._motion_valid = False
                    self._measured_velocity[:] = 0.
                return
            self._actual_time, self._actual_pose, self._actual_received = stamp, actual.copy(), now
        if now-self._actual_received > self.config['measured_velocity_timeout']:
            self._motion_valid = False
            self._measured_velocity[:] = 0.

    @property
    def last_command_time(self):
        return self._last_now

    @property
    def last_command_twist(self):
        return self._last_output.copy()

    def _execution_feedback(self, feedback, now):
        """Validate telemetry without letting a bad sample disable P/D control."""
        if feedback is None:
            return None, 'feedback_missing'
        if not isinstance(feedback, ExecutionFeedback):
            return None, 'feedback_invalid'
        try:
            if not isinstance(feedback.valid, (bool, np.bool_)) or not feedback.valid:
                raise ValueError('invalid')
            stamp = _number(feedback.stamp, 'execution stamp')
            command_time = _number(feedback.command_time, 'execution command_time')
            if (stamp > now+1e-6 or command_time > stamp+1e-6 or
                    feedback.source not in ('command', 'measured')):
                raise ValueError('invalid execution clock/source')
            if len(feedback.limited) != 2 or not all(isinstance(x, (bool, np.bool_)) for x in feedback.limited):
                raise ValueError('invalid saturation flags')
            def twist(value):
                result = np.asarray(value, dtype=float)
                if result.shape != (6,) or not np.isfinite(result).all() or not math.isfinite(np.linalg.norm(result)):
                    raise ValueError('invalid execution twist')
                return result.copy()
            requested = twist(feedback.requested_twist)
            effective = None if feedback.effective_twist is None else twist(feedback.effective_twist)
            if now-stamp > self.config['execution_feedback_timeout']:
                return None, 'feedback_stale'
            if now-command_time > self.config['execution_command_timeout']:
                return None, 'feedback_command_expired'
            if self._session_start is not None and command_time < self._session_start:
                return None, 'feedback_before_reset'
            if (self._execution_stamp is not None and stamp < self._execution_stamp-1e-6 or
                    self._execution_command_time is not None and command_time < self._execution_command_time-1e-6):
                return None, 'feedback_out_of_order'
            while (self._command_history and
                   now-self._command_history[0][0] > self.config['execution_command_timeout']+1e-6):
                self._command_history.popleft()
            if not self._command_history:
                return None, 'feedback_unmatched'
            matched_time, matched_output = min(self._command_history, key=lambda item: abs(item[0]-command_time))
            if (abs(matched_time-command_time) > 1e-6 or
                    not np.allclose(requested, matched_output, rtol=1e-5, atol=1e-7)):
                return None, 'feedback_unmatched'
            self._execution_stamp, self._execution_command_time = stamp, command_time
            return dict(requested=requested, effective=effective,
                        limited=tuple(bool(x) for x in feedback.limited)), 'feedback_valid'
        except (ValueError, TypeError, OverflowError):
            return None, 'feedback_invalid'

    @staticmethod
    def _unwind_only(integral, step):
        """Unknown capacity may unwind old I toward zero, never create new I."""
        decreasing = integral*step < 0.
        candidate = integral+step
        return np.where(decreasing, np.sign(integral)*np.maximum(0., np.sign(integral)*candidate), integral)

    def _integral_step(self, error, elapsed, feedback):
        step = error*elapsed
        if feedback is None:
            return self._unwind_only(self._integral, step)
        integral = self._integral+step
        for index, block in enumerate((slice(0, 3), slice(3, 6))):
            if not feedback['limited'][index]:
                continue
            effective = feedback['effective']
            residual = None if effective is None else feedback['requested'][block]-effective[block]
            if residual is None or np.linalg.norm(residual) < 1e-12:
                integral[block] = self._unwind_only(self._integral[block], step[block])
            elif np.dot(error[block], residual) > 0.:
                integral[block] = self._integral[block]
        return integral

    def _observe_cpv_intervals(self, change, interval):
        """Confirm a direction, estimate observed braking, and stabilize steady motion."""
        raw = change/interval
        if not self._target_intervals:
            self._stationary_press = self.pressed_at is not None and self.motion_settled
        self._target_intervals.append((change, interval))
        recent = list(self._target_intervals)[-4:]
        intervals = np.array([v/d for v, d in recent])
        mean = sum(v for v, _ in recent)/sum(d for _, d in recent)
        for block in (slice(0, 3), slice(3, 6)):
            if raw[block] @ self._previous_interval_velocity[block] <= 0.:
                # A jump, reversal or stationary sample alone cannot
                # establish ongoing motion along the new direction.
                self._target_velocity[block] = 0.
                self._target_acceleration[block] = 0.
            elif (len(intervals) >= 2 and raw[block] @ raw[block] <
                  .98*float(self._previous_interval_velocity[block] @ raw[block])):
                # A sampled interval velocity is centered half a sample
                # behind its timestamp. On a measured slowdown estimate
                # its slope there, before low-pass lag hides the stop.
                previous_dt = self._target_intervals[-2][1]
                accel = (raw[block]-self._previous_interval_velocity[block])/(.5*(previous_dt+interval))
                self._target_acceleration[block] = accel
                self._target_velocity[block] = raw[block]
            elif len(intervals) == 4:
                spread = np.max(np.linalg.norm(intervals[:, block]-mean[block], axis=1))
                if spread <= .04*np.linalg.norm(mean[block]):
                    # At constant speed timing noise must not be
                    # interpreted as an impending stop.
                    self._target_velocity[block] = mean[block]
                    self._target_acceleration[block] = 0.
        self._previous_interval_velocity = raw

    def _feedforward(self, target, now, target_time, received_time=None):
        config = self.config
        if self._target_time is not None and target_time > self._target_time:
            dt = target_time-self._target_time
            if dt <= config['max_dt']:
                change = np.r_[target[:3]-self._target_pose[:3],
                    (Rotation.from_quat(target[3:]) * Rotation.from_quat(self._target_pose[3:]).inv()).as_rotvec()]
                alpha = _alpha(dt, config['velocity_filter_time_constant'])
                interval = max(dt, config['min_dt'])
                dv = alpha*(change/interval-self._target_velocity)
                self._target_velocity += dv
                if config['target_acceleration_gain'] or config['velocity_lookahead_s']:
                    self._target_acceleration += _alpha(dt, config['derivative_filter_time_constant'])*(
                        dv/interval-self._target_acceleration)
                if config['joint_command_mode'] in TRACKING_MODES:
                    self._observe_cpv_intervals(change, interval)
            else:
                self._target_intervals.clear()
                self._previous_interval_velocity[:] = 0.
                self._target_velocity[:] = 0.
                self._target_acceleration[:] = 0.
        if self._target_time is None or target_time > self._target_time:
            self._target_time, self._target_pose = target_time, target.copy()
        age = max(0., now-target_time)
        hold, expiry = config['feedforward_hold_time'], config['feedforward_validity']
        if received_time is not None:
            # Camera transport consumes exposure age even with uninterrupted frames.
            # Credit at most one hold interval, never IK or control-loop latency.
            age -= min(hold, max(0., received_time-target_time))
        if age <= hold:
            weight = 1.
        elif age >= expiry-1e-12:
            weight = 0.
        else:
            weight = .5*(1.+math.cos(math.pi*(age-hold)/(expiry-hold)))
        self._target_freshness = weight
        return self._target_velocity*weight

    def _marker_fit(self):
        """Fit a gentle drag in source time. Reject steps, stops and sharp reversals."""
        if len(self._target_intervals) < 5:
            return None
        recent = list(self._target_intervals)[-5:]
        dt = np.array([t for _, t in recent])
        if dt.min() < .012 or dt.max() > .075 or dt.sum() > .24:
            return None
        delta = np.array([x[:3] for x, _ in recent])
        if np.any(delta @ delta[-1] <= 0.):
            return None
        times = np.r_[0., dt.cumsum()] - dt.sum()
        xyz = np.vstack((np.zeros(3), delta.cumsum(axis=0)))
        basis = np.column_stack((np.ones_like(times), times, .5*times**2))
        fit = np.linalg.lstsq(basis, xyz, rcond=None)[0]
        velocity, acceleration = fit[1:]
        residual = np.linalg.norm(basis @ fit-xyz, axis=1)
        # A new sample that contradicts the fit must take precedence.
        innovation = delta[-1]-dt[-1]*(velocity-.5*dt[-1]*acceleration)
        if (residual.max() > .00015 or np.linalg.norm(innovation) > .0002
                or velocity @ delta[-1] <= 0. or np.linalg.norm(acceleration) > .15):
            return None
        return velocity, acceleration

    def _marker_rotation_motion(self):
        """Estimate base-frame swing rates at the newest verified marker."""
        recent = list(self._target_intervals)[-4:]
        if len(recent) < 2:
            return None
        dt = np.array([t for _, t in recent])
        if dt.min() < .005 or dt.max() > .075:
            return None
        rates = np.array([delta[3:]/interval for delta, interval in recent])
        if rates[-1] @ rates[-2] <= 0.:
            return None
        # Rotation increments are interval averages. Fit their midpoint times,
        # rejecting inconsistent samples rather than differentiating IK jitter.
        times = np.cumsum(dt)-dt.sum()-.5*dt
        basis = np.column_stack((np.ones_like(times), times))
        fit = np.linalg.lstsq(basis, rates, rcond=None)[0]
        if (np.linalg.norm(fit[1]) > (self.config['angular_acceleration'] or 1.5)
                or np.max(np.linalg.norm(basis @ fit-rates, axis=1)) > .02):
            return None
        return fit

    def _linear_prediction(self, age, scale):
        """Estimate velocity at the exposure and at execution from verified intervals."""
        zero = np.zeros(3)
        if (len(self._target_intervals) == 1 and self.pressed_at is not None
                and self._stationary_press and self._target_freshness):
            # Only a verified stationary press can anchor a smooth first ramp.
            # Reject steps; budget one input period plus bounded IK handover.
            change, dt = self._target_intervals[0]
            travel = np.linalg.norm(change[:3])
            if (abs(self._target_time-self.pressed_at-dt) < 1e-6 and .015 <= dt <= .055
                    and age < min(.06, dt+.025) and .00015*dt < travel <= .001*dt
                    and np.linalg.norm(change[3:]) < 1e-6):
                jerk = _cap(6.*change[:3]/dt**3, 2.)
                horizon = dt+age+self.config['tracking_response_s']
                future = _cap(.5*jerk*horizon**2, min(.012, scale*self.config['linear_speed']))
                return zero, self._target_freshness*future
        if len(self._target_intervals) < 2 or not self._target_freshness:
            return zero, zero
        prior, previous_dt = self._target_intervals[-2]
        change, dt = self._target_intervals[-1]
        velocity = change[:3]/dt
        previous = prior[:3]/previous_dt
        if not np.any(velocity):
            return zero, zero
        if self.smooth_marker:
            fit = self._marker_fit()
            if (fit is not None and self.config['position_normal'] and self.config['adaptive_estimator']):
                # A long quadratic fit can still have a small position residual
                # at the onset of braking. Check its slope against the fresh
                # intervals before extrapolating it across the execution delay.
                recent = 2.*(velocity-previous)/(dt+previous_dt)
                span = sum(interval for _, interval in list(self._target_intervals)[-5:])
                horizon = span+age+self.config['tracking_response_s']
                if .5*horizon**2*np.linalg.norm(recent-fit[1]) > self.config['position_tolerance']:
                    fit = None
            if fit is not None:
                current, acceleration = fit
                self._linear_accel = acceleration*self._target_freshness
                speed = scale*self.config['linear_speed']
                displacement = age*_cap(current + .5*age*acceleration, speed)
                future = current + (age+self.config['tracking_response_s'])*acceleration
                if future @ velocity < 0.:
                    future = zero
                return self._target_freshness*displacement, self._target_freshness*_cap(future, speed)
        # Interval velocities are centered at their midpoints. Ignore curvature
        # unsupported by the configured acceleration or irregular marker samples.
        acceleration = (velocity-previous)*2./(dt+previous_dt)
        limit = self.config['linear_acceleration'] or .55
        smooth_turn = False
        if np.linalg.norm(acceleration) > limit or min(dt, previous_dt) < .005:
            if velocity @ previous <= 0.:
                return zero, zero
            acceleration = zero
        elif (len(self._target_intervals) == 2 and np.linalg.norm(previous) < .001
              and acceleration @ velocity > 0. and velocity @ previous > 0.):
            # For a smooth departure from rest, acceleration grows from zero.
            # The two observed velocities constrain its slope at the boundary.
            horizon = .5*(dt+previous_dt+age+self.config['tracking_response_s'])
            jerk = _cap(acceleration/previous_dt, 2.)
            acceleration = _cap(acceleration+horizon*jerk, limit)
        elif len(self._target_intervals) >= 3:
            older, older_dt = self._target_intervals[-3]
            prior_acceleration = (previous-older[:3]/older_dt)*2./(previous_dt+older_dt)
            # Extrapolate the slope only over a resolved, smooth ramp.
            # Compare against a time-weighted baseline to reject timestamp jitter
            # in consecutive nearly constant-speed marker updates.
            # A speed extremum on a curved trajectory can look like cruise
            # for two or three intervals. Require a longer flat history.
            prior_steady = False
            if len(self._target_intervals) == self._target_intervals.maxlen:
                history = list(self._target_intervals)[:-1]
                baseline = sum(v[:3] for v, _ in history)/sum(h for _, h in history)
                prior_steady = all(np.linalg.norm(v[:3]/h-baseline) < .00035 for v, h in history)
                # Shared timestamp noise shifts adjacent speeds oppositely.
                residual = velocity-baseline + .5*previous_dt/dt*(previous-baseline)
            if prior_steady and np.linalg.norm(residual) < .00022:
                velocity = (change[:3]+prior[:3]+older[:3])/(dt+previous_dt+older_dt)
                acceleration = zero
            elif prior_steady and np.linalg.norm(acceleration) < .04:
                # At a smooth departure from rest or cruise the first position
                # residual is j*dt³/6. Bound the inferred jerk against input noise.
                jerk = _cap(6.*residual/dt**2, 2.)
                horizon = age+self.config['tracking_response_s']
                acceleration = _cap(jerk*(dt+horizon)**2/(dt+2.*horizon), limit)
            elif prior_acceleration @ acceleration > 0.:
                slope = (acceleration-prior_acceleration)*3./(dt+previous_dt+older_dt)
                horizon = .5*(dt+previous_dt+age+self.config['tracking_response_s'])
                smooth_turn = np.linalg.norm(acceleration-prior_acceleration) < .15*np.linalg.norm(acceleration)
                acceleration += _cap(horizon*slope, np.linalg.norm(acceleration))
                acceleration = _cap(acceleration, limit)
        speed = scale*self.config['linear_speed']
        self._linear_accel = acceleration*self._target_freshness
        current = velocity + .5*dt*acceleration
        displacement = age*_cap(current + .5*age*acceleration, speed)
        future = current + (age+self.config['tracking_response_s'])*acceleration
        if (self.config['acceleration_feedforward'] and acceleration @ velocity > 0.
                and np.linalg.norm(previous) < np.linalg.norm(velocity)):
            # One extra bounded fraction of a marker interval for the joint
            # ramp. Do not extend this lead across a turn or on release.
            future += min(.008, .25*dt)*acceleration
        if future @ velocity < 0. and velocity @ previous > 0. and not smooth_turn:
            future = zero
        return self._target_freshness*displacement, self._target_freshness*_cap(future, speed)

    def _tracking_anchor(self, index, measured, feedback):
        block = slice(3*index, 3*index+3)
        previous = self._last_output[block]
        if not self.antiwindup_limited[index]:
            return previous
        if not self.config['directional_tracking_limit'] or feedback is None or feedback['effective'] is None:
            return measured
        residual = feedback['requested'][block]-feedback['effective'][block]
        norm = np.linalg.norm(residual)
        if norm < 1e-8:
            return previous
        axis = residual/norm
        ceiling = max(0., float(feedback['effective'][block] @ axis))
        return previous - max(0., float(previous @ axis)-ceiling)*axis

    def _limit(self, values, dt, scale):
        config = self.config
        output = np.r_[_cap(values[:3], config['linear_speed']*scale),
                       _cap(values[3:], config['angular_speed']*scale)]
        for block, name in ((slice(0, 3), 'linear_acceleration'), (slice(3, 6), 'angular_acceleration')):
            maximum = config[name]
            if maximum is not None:
                output[block] = self._last_output[block] + _cap(
                    output[block]-self._last_output[block], maximum*scale*dt)
        # A reduced operator speed cap takes priority over a previous output.
        return np.r_[_cap(output[:3], config['linear_speed']*scale),
                     _cap(output[3:], config['angular_speed']*scale)]

    def update(self, target_pose7, actual_pose7, now, target_time, speed_scale,
               feedforward_active=True, execution_feedback=None, actual_time=None, *, linear_feedforward=None, received_time=None,
               measured_target_velocity=None, measured_target_acceleration=None,
               measured_target_speed_limit=None, feedback_age_s=0., prediction_trim_s=0.,
               limit_pursuit=False, measured_rotation_motion=None):
        """Compute a twist with optional source-timed release braking.

        feedforward_active=False immediately clears the velocity estimate while
        retaining target/time validation and normal P/I/D feedback correction.
        With actual_time, actual pose differences estimate measured velocity;
        release enables terminal damping, without target-derivative kick.
        PI needs fresh ExecutionFeedback to grow I. Missing/stale telemetry
        freezes growth while still allowing existing I to unwind toward zero.
        """
        target, actual = _pose(target_pose7), _pose(actual_pose7)
        feedback_age_s = _number(feedback_age_s, 'feedback_age_s')
        now, target_time = _number(now, 'now'), _number(target_time, 'target_time')
        scale = _number(speed_scale, 'speed_scale')
        if not isinstance(feedforward_active, (bool, np.bool_)):
            raise ValueError('feedforward_active must be a boolean')
        if linear_feedforward is not None:
            linear_feedforward = np.asarray(linear_feedforward, dtype=float)
            if linear_feedforward.shape != (3,) or not np.isfinite(linear_feedforward).all():
                raise ValueError('linear_feedforward must have three finite components')
        if scale > 1. or target_time > now+1e-9:
            raise ValueError('speed_scale must be <= 1 and target_time must not be in the future')
        if self._last_now is not None and now <= self._last_now:
            raise ValueError('Control time must advance monotonically')
        if self._target_time is not None and target_time < self._target_time:
            raise ValueError('Verified target time must not move backwards')
        if self._target_time == target_time:
            distance = np.linalg.norm(target[:3]-self._target_pose[:3])
            angle = np.linalg.norm((Rotation.from_quat(target[3:]) *
                                   Rotation.from_quat(self._target_pose[3:]).inv()).as_rotvec())
            if distance > 1e-12 or angle > 1e-12:
                raise ValueError('A changed verified target requires a new target_time')
        elapsed = 0. if self._last_now is None else now-self._last_now
        if elapsed > self.config['max_dt']:
            self.reset()  # No old integral, derivative or velocity can bridge a timing gap.
            elapsed = 0.
        if self._session_start is None:
            self._session_start = now
        self._observe_motion(actual, actual_time, now)
        config, algorithm = self.config, self.config['algorithm']
        if received_time is not None:
            received_time = _number(received_time, 'received_time')
            if received_time > now+1e-9 or received_time < target_time-1e-9:
                raise ValueError('Receipt must fall between target_time and now')
        self._linear_accel = np.zeros(3)
        feedforward = self._feedforward(target, now, target_time, received_time)
        if not feedforward_active:
            self.pressed_at = None
            self._target_intervals.clear()
            self._previous_interval_velocity[:] = 0.
            self._target_velocity[:] = 0.
            self._target_acceleration[:] = 0.
            feedforward = np.zeros(6)
        predictive = (config['joint_command_mode'] in TRACKING_MODES and config['tracking_response_s'] > 0.
                      and feedforward_active and algorithm.startswith('feedforward_'))
        if config['joint_command_mode'] in TRACKING_MODES:
            if measured_target_velocity is not None and feedforward_active:
                velocity = np.asarray(measured_target_velocity, dtype=float)
                if velocity.shape != (3,) or not np.isfinite(velocity).all():
                    raise ValueError('Measured target velocity must have three finite components')
                measured_limit = scale*config['linear_speed']
                if measured_target_speed_limit is not None:
                    measured_limit = min(measured_limit, _number(measured_target_speed_limit, 'measured_target_speed_limit'))
                feedforward[:3] = self._target_freshness*_cap(velocity, measured_limit)
            observed_velocity = feedforward.copy()
            for block in (slice(0, 3), slice(3, 6)):
                if block.start == 0 and (measured_target_velocity is not None or predictive):
                    # Acceleration derived from coalesced IK poses belongs to a different signal.
                    continue
                v = feedforward[block]
                speed2 = float(v @ v)
                if speed2 > 1e-12:
                    # Anticipate sustained braking without commanding a reversal
                    # before the observed target actually changes direction.
                    acceleration = self._target_freshness*self._target_acceleration[block]
                    v *= np.clip(1.+config['velocity_lookahead_s']*(acceleration @ v)/speed2, 0., 1.)
            self.tracking_feedforward = (np.r_[_cap(feedforward[:3], scale*config['linear_speed']),
                                               _cap(feedforward[3:], scale*config['angular_speed'])]
                                         if algorithm.startswith('feedforward_') else np.zeros(6))
            # Compare measured and reference poses at the same instant. The
            # freshness envelope removes extrapolation when updates disappear.
            age = min(max(0., now-target_time)+config['target_lead_s'], config['feedforward_validity'])
            target = target.copy()
            displacement = age*self.tracking_feedforward
            if algorithm.startswith('feedforward_'):
                # During deceleration allow a temporary gap proportional to
                # the speed to shed. It vanishes at constant speed and at rest.
                loss = observed_velocity-feedforward
                displacement[:3] -= _cap(config['settling_linear_prediction_time']*loss[:3],
                                         config['linear_braking_distance'])
                displacement[3:] -= _cap(config['settling_angular_prediction_time']*loss[3:],
                                         config['angular_braking_distance'])
            if predictive and measured_target_velocity is None:
                displacement[:3], feedforward[:3] = self._linear_prediction(age, scale)
                self.tracking_feedforward[:3] = feedforward[:3]
            elif predictive and measured_target_acceleration is not None:
                acceleration = np.asarray(measured_target_acceleration, dtype=float)
                if acceleration.shape != (3,) or not np.isfinite(acceleration).all():
                    raise ValueError('Measured target acceleration must have three finite components')
                acceleration = self._target_freshness*_cap(acceleration, config['linear_acceleration'] or .55)
                # Prediction must respect the source's own velocity cap and
                # decay at the same rate as a held observation.
                self._linear_accel = acceleration
                limit = self._target_freshness*measured_limit
                trim = _number(prediction_trim_s, 'prediction_trim_s', minimum=-.015)
                if trim > .015:
                    raise ValueError('Prediction trim exceeds 15 ms')
                projected_age = np.clip(age+trim, 0., config['feedforward_validity'])
                displacement[:3] = projected_age*_cap(feedforward[:3]+.5*projected_age*acceleration, limit)
                feedforward[:3] = _cap(feedforward[:3]+(projected_age+config['tracking_response_s'])*acceleration, limit)
                self.tracking_feedforward[:3] = feedforward[:3]
            if (predictive and config['position_normal'] and config['adaptive_estimator']
                    and measured_rotation_motion is None and measured_target_velocity is None):
                measured_rotation_motion = self._marker_rotation_motion()
            if predictive and measured_rotation_motion is not None:
                rates = np.asarray(measured_rotation_motion, dtype=float)
                if rates.shape != (2, 3) or not np.isfinite(rates).all():
                    raise ValueError('Invalid normal angular velocity or acceleration')
                omega, alpha = rates*self._target_freshness
                angular_cap = scale*config['angular_speed']*self._target_freshness
                alpha = _cap(alpha, scale*(config['angular_acceleration'] or 1.5))
                displacement[3:] = age*_cap(omega+.5*age*alpha, angular_cap)
                feedforward[3:] = _cap(omega+(age+config['tracking_response_s'])*alpha, angular_cap)
                self.tracking_feedforward[3:] = feedforward[3:]
            target[:3] += displacement[:3]
            target[3:] = (Rotation.from_rotvec(displacement[3:]) * Rotation.from_quat(target[3:])).as_quat()
            if config['position_normal']:
                from .task_priority import swing_target
                target = swing_target(target, actual)
                axis = Rotation.from_quat(actual[3:]).as_matrix()[:, 2]
                feedforward[3:] -= axis*(axis @ feedforward[3:])
                self.tracking_feedforward[3:] = feedforward[3:]
            self.tracking_goal = target
        rotation_error = Rotation.from_quat(target[3:])*Rotation.from_quat(actual[3:]).inv()
        raw_error = np.r_[target[:3]-actual[:3], rotation_error.as_rotvec()]
        if predictive and self._motion_valid and np.any(feedforward[:3]):
            # The last encoder sample predates this control tick. Align the P
            # error only; the braking envelope still uses the measured pose.
            raw_error[:3] -= min(feedback_age_s, .02)*self._measured_velocity[:3]
        error = raw_error.copy()
        arrived = (np.linalg.norm(error[:3]) <= config['position_tolerance'],
                   np.linalg.norm(error[3:]) <= config['orientation_tolerance'])
        if arrived[0]:
            error[:3] = 0.
            self._integral[:3] = 0.
        if arrived[1]:
            error[3:] = 0.
            self._integral[3:] = 0.
        if self._previous_error is not None and elapsed > 0.:
            dt = max(elapsed, config['min_dt'])
            derivative = np.r_[(raw_error[:3]-self._previous_error[:3])/dt,
                (rotation_error*self._previous_rotation_error.inv()).as_rotvec()/dt]
            self._derivative += _alpha(elapsed, config['derivative_filter_time_constant'])*(derivative-self._derivative)
        gains = config['gains'][algorithm]
        kp = np.array([gains['position_gain']]*3 + [gains['orientation_gain']]*3)
        ki = np.array([gains['position_i_gain']]*3 + [gains['orientation_i_gain']]*3)
        kd = np.array([gains['position_d_gain']]*3 + [gains['orientation_d_gain']]*3)
        feedback, feedback_state = self._execution_feedback(execution_feedback, now)
        self.antiwindup_limited = feedback['limited'] if feedback is not None else (False, False)
        self.antiwindup_state = feedback_state if algorithm == 'pi' else 'inactive'
        integral = self._integral_step(error, elapsed, feedback) if algorithm == 'pi' and scale else np.zeros(6)
        integral = np.r_[_cap(integral[:3], config['integral_position_limit']),
                         _cap(integral[3:], config['integral_orientation_limit'])]
        base = kp*error
        if algorithm in ('pd', 'feedforward_pd'):
            base += kd*self._derivative
        if algorithm.startswith('feedforward_'):
            base += feedforward
        if linear_feedforward is not None:
            base[:3] += linear_feedforward
        continuous_tracking = feedforward_active and config['joint_command_mode'] in TRACKING_MODES
        if (not feedforward_active or continuous_tracking) and self._motion_valid:
            # On release, use actual motion to brake before the measured pose
            # crosses the target: Kp*(error - T*measured_velocity). Unlike a
            # target-error derivative, a target step cannot cause a D kick.
            correction = np.zeros(6)
            for block, name, tolerance, velocity_tolerance in (
                    (slice(0, 3), 'settling_linear_prediction_time', 'position_tolerance', 'hold_linear_velocity_tolerance'),
                    (slice(3, 6), 'settling_angular_prediction_time', 'orientation_tolerance', 'hold_angular_velocity_tolerance')):
                velocity = self._measured_velocity[block]
                rate_estimated = block.start == 0 or measured_rotation_motion is not None
                if predictive and rate_estimated and np.any(feedforward[block]):
                    correction[block] = config['relative_velocity_gain']*(velocity-feedforward[block])
                    continue
                if continuous_tracking:
                    # Damp only motion already carrying the TCP toward/past the
                    # goal, never amplify a new target velocity on a reversal.
                    speed = np.linalg.norm(velocity)
                    if speed <= config[velocity_tolerance]:
                        continue
                    axis = velocity/speed
                    closing = speed-max(0., float(feedforward[block] @ axis))
                    if closing <= 0.:
                        continue
                    velocity = closing*axis
                if block.start == 0 and linear_feedforward is not None:
                    # Brake relative to the moving board. On reversal the old
                    # direction needs damping even while feedforward is active.
                    velocity = velocity-linear_feedforward
                speed = float(np.linalg.norm(velocity))
                horizon = config[name]
                if not horizon or speed <= config[velocity_tolerance]:
                    continue
                distance = (max(0., float(raw_error[block] @ (velocity/speed)))
                            if continuous_tracking else float(np.linalg.norm(raw_error[block])))
                risk_distance = horizon*speed + config[tolerance]
                # Full damping near the predicted crossing; blend out over a
                # second stopping distance. Far-goal pursuit remains unchanged.
                weight = (1. if np.dot(raw_error[block], velocity) < 0. else
                          float(np.clip(2.-distance/max(risk_distance, 1e-15), 0., 1.)))
                correction[block] = weight*kp[block]*horizon*velocity
            base -= correction
            self.settling_braking = bool(np.any(correction))
        if (predictive and limit_pursuit and measured_target_velocity is not None
                and measured_target_acceleration is not None and np.any(feedforward[:3])
                and scale and config['linear_acceleration']):
            # Avoid spending all acceleration on recovery at the beginning of
            # a turn. Leave the moving reference intact, limit only pursuit.
            capacity = scale*config['linear_acceleration']
            # Include the acceleration needed to shed current speed over a
            # quarter second. At peak velocity instantaneous acceleration
            # alone is nearly zero, even on a fast oscillating target.
            demand = np.hypot(np.linalg.norm(acceleration), np.linalg.norm(measured_target_velocity)/.25)/capacity
            # Use a decaying peak to avoid releasing the correction cap
            # abruptly as estimates cross zero at a reversal.
            self._pursuit_load = max(min(1., demand), self._pursuit_load*np.exp(-elapsed/.5))
            threshold = .58 if config['acceleration_feedforward'] else .65
            blend = np.clip((self._pursuit_load-threshold)/.2, 0., 1.)
            correction = base[:3]-feedforward[:3]
            allowance = .35*capacity*config['tracking_response_s']+.25*np.linalg.norm(raw_error[:3])
            base[:3] += blend*(_cap(correction, allowance)-correction)
        else:
            self._pursuit_load = 0.
        proposed = base + ki*integral
        dt = max(elapsed, config['min_dt'])
        self.desired_twist = proposed.copy()
        reference = self.tracking_feedforward
        self.motion_diagnostics = dict(freshness=float(self._target_freshness),
                                       prediction_age_s=now-target_time)
        if (predictive and config['acceleration_feedforward'] and config['linear_acceleration']
                and np.any(reference[:3]) and scale):
            # Reference acceleration gets first use of the slew budget. Velocity
            # feedback acts on the remaining mismatch, without integrating twice.
            # Marker mode has no configured Cartesian slew limit. Joint-space
            # feasibility is enforced in the priority solve at the actual pose.
            maximum = scale*config['linear_acceleration']
            response = max(dt, config['tracking_response_s'])
            # High curvature: damp the relative velocity before the velocity
            # zero crossing, even when the TCP still trails the target.
            load = np.clip((self._pursuit_load-.5)/.4, 0., 1.)
            response = max(dt, response*1.75*load)
            anticipatory = (1.-.45*load)*self._linear_accel
            mismatch = proposed[:3]-self._last_output[:3]-dt*anticipatory
            if load == 0.:
                # At low demand, retain the velocity loop's normal vector slew.
                anticipatory = np.zeros(3)
                mismatch = proposed[:3]-self._last_output[:3]
            accel, share = allocate_acceleration(anticipatory, mismatch/response, maximum)
            proposed[:3] = self._last_output[:3]+dt*accel
            self.motion_diagnostics.update(feedback_share=share, acceleration=self._linear_accel.tolist())
        output = self._limit(proposed, dt, scale)
        self.motion_diagnostics.update(
            linear_limited=bool(np.linalg.norm(output[:3]-self.desired_twist[:3]) > 1e-6),
            angular_limited=bool(np.linalg.norm(output[3:]-self.desired_twist[3:]) > 1e-6))
        # Conditional integration: do not accumulate error that pushes further
        # into either a velocity or optional Cartesian acceleration saturation.
        if algorithm == 'pi':
            for block in (slice(0, 3), slice(3, 6)):
                if np.dot(error[block], proposed[block]-output[block]) > 1e-15:
                    integral[block] = self._integral[block]
            if feedback is not None:
                self.antiwindup_state = ('tracking' if feedback['effective'] is not None else
                                        'limited_freeze') if any(feedback['limited']) else 'normal'
                if feedback['effective'] is not None and scale:
                    alpha = _alpha(elapsed, config['antiwindup_tracking_time_constant'])
                    for index, block in enumerate((slice(0, 3), slice(3, 6))):
                        if feedback['limited'][index]:
                            delta = alpha*(feedback['effective'][block]-feedback['requested'][block])
                            correction = np.divide(delta, ki[block], out=np.zeros(3), where=ki[block]>0.)
                            if config['antiwindup_mode'] == 'clamped_tracking':
                                # Back-calculation only removes existing I that
                                # pushes into a reported limit. It cannot invent
                                # opposite I to cancel a saturated P term. Normal
                                # reverse-error integration above may cross zero.
                                integral[block] = self._unwind_only(integral[block], correction)
                            else:
                                integral[block] += correction
            integral[ki == 0.] = 0.
            for inside, block in zip(arrived, (slice(0, 3), slice(3, 6))):
                if inside:
                    integral[block] = 0.
            integral = np.r_[_cap(integral[:3], config['integral_position_limit']),
                             _cap(integral[3:], config['integral_orientation_limit'])]
            output = self._limit(base+ki*integral, dt, scale)
        if config['attitude_backstepping']:
            integral[3:] = 0.
            output[3:] = 0.
            if self._motion_valid and elapsed > 0. and scale > 0.:
                measured = self._measured_velocity[3:]
                previous = self._last_output[3:]
                anchor = self._tracking_anchor(1, measured, feedback)
                target_rot, actual_rot = Rotation.from_quat(target[3:]), Rotation.from_quat(actual[3:])
                reference = feedforward[3:]
                horizon = config['attitude_lookahead_s']
                if horizon:
                    tau = config['attitude_response_s']
                    fraction = _alpha(horizon, tau)
                    gap = anchor-measured
                    increment = horizon*anchor - tau*fraction*gap
                    actual_rot = Rotation.from_rotvec(increment)*actual_rot
                    measured = measured + fraction*gap
                lead = horizon+config['target_lead_s']
                if lead:
                    target_rot = Rotation.from_rotvec(lead*reference)*target_rot
                accel = backstepping_acceleration(target_rot, actual_rot, reference, measured,
                    config['backstepping_k1'], config['backstepping_k2'])
                accel += config['target_acceleration_gain']*self._target_freshness*self._target_acceleration[3:]
                delta = anchor + elapsed*accel - previous
                if config['angular_acceleration'] is not None:
                    delta = _cap(delta, elapsed*scale*config['angular_acceleration'])
                output[3:] = _cap(previous+delta, scale*config['angular_speed'])
        if not np.all(np.isfinite(output)):
            raise ValueError('Cartesian controller produced nonfinite output')
        self._integral = integral
        self._previous_error, self._previous_rotation_error = raw_error.copy(), rotation_error
        self._last_now, self._last_output = now, output.copy()
        self._command_history.append((now, output.copy()))
        return output


class DirectPBVS(CartesianController):
    """Base-frame pose feedback with independent translation/rotation stopping envelopes."""

    def __init__(self, config, *, linear_braking_delay_s=0.):
        super().__init__(config)
        self.record_linear_trial = False
        self.linear_trial = None
        self.linear_braking_delay_s = _number(linear_braking_delay_s, "linear_braking_delay_s")
        if any(self.config[key] is None for key in ('linear_acceleration', 'angular_acceleration')):
            raise ValueError('Direct PBVS requires positive linear and angular acceleration limits')

    def update(self, target_pose7, actual_pose7, now, target_time, speed_scale,
               feedforward_active=True, execution_feedback=None, actual_time=None, *,
               linear_feedforward=None, angular_feedforward=None, remaining=None, reaction_s=0.):
        target, actual = _pose(target_pose7), _pose(actual_pose7)
        if not np.isfinite(target_time) or target_time > now:
            raise ValueError('Invalid PBVS target timestamp')
        if remaining is not None and (np.shape(remaining) != (2,) or not np.all(np.isfinite(remaining))
                                      or min(remaining) < 0 or not np.isfinite(reaction_s) or reaction_s < 0):
            raise ValueError('Invalid verified stopping envelope')
        if linear_feedforward is not None and (np.shape(linear_feedforward) != (3,)
                                               or not np.all(np.isfinite(linear_feedforward))):
            raise ValueError('Invalid PBVS feedforward velocity')
        if angular_feedforward is not None and (np.shape(angular_feedforward) != (3,)
                                                or not np.all(np.isfinite(angular_feedforward))):
            raise ValueError('Invalid PBVS angular feedforward velocity')
        if not 0 <= speed_scale <= 1 or not np.isfinite(now):
            raise ValueError('Invalid PBVS time or speed')
        dt = self.config['min_dt'] if self._last_now is None else now-self._last_now
        if dt <= 0 or dt > self.config['max_dt']:
            self.reset()
            dt = self.config['min_dt']
        self._observe_motion(actual, actual_time, now)
        rotation = Rotation.from_quat(target[3:])*Rotation.from_quat(actual[3:]).inv()
        errors = (target[:3]-actual[:3], rotation.as_rotvec())
        gains = self.config['gains']['feedforward_p']
        command = np.zeros(6)
        self.desired_twist = np.zeros(6)
        for i, (kind, gain, tol) in enumerate((('linear', 'position_gain', 'position_tolerance'),
                                                ('angular', 'orientation_gain', 'orientation_tolerance'))):
            block = slice(3*i, 3*i+3)
            acceleration = self.config[kind+'_acceleration']
            distance = np.linalg.norm(errors[i])
            cap = speed_scale*self.config[kind+'_speed']
            available = distance
            closing = None
            if i == 0 and angular_feedforward is None and self.linear_braking_delay_s and self._motion_valid and distance > 0.:
                # Only motion closing the gap consumes the remaining braking distance.
                relative_velocity = self._measured_velocity[:3]
                if linear_feedforward is not None:
                    relative_velocity = relative_velocity - linear_feedforward
                closing = max(0., float(relative_velocity @ (errors[i] / distance)))
                available = max(0., distance - closing * self.linear_braking_delay_s)
            correction = _cap(gains[gain]*errors[i], min(gains[gain]*available,
                                                        np.sqrt(2*acceleration*available)))
            if distance <= self.config[tol]:
                correction[:] = 0.
            if not i and linear_feedforward is not None:
                correction += np.asarray(linear_feedforward, dtype=float)
            if angular_feedforward is not None:
                # Track the moving reference velocity with bounded position
                # feedback. Account for queued motion before chasing an error
                # that will already have closed when this command takes effect.
                reference = angular_feedforward if i else linear_feedforward
                reference = np.zeros(3) if reference is None else np.asarray(reference)
                previous = self._last_output[block]
                velocity = self._measured_velocity[block] if self._motion_valid else previous
                error = errors[i] if distance > self.config[tol] else np.zeros(3)
                projected = error - self.linear_braking_delay_s*velocity
                correction = reference + .5*gains[gain]*projected
            if remaining is not None:
                delay = reaction_s*acceleration
                cap = min(cap, np.sqrt(delay**2+2*acceleration*max(0., remaining[i]))-delay)
            desired = _cap(correction, cap)
            self.desired_twist[block] = desired
            previous = self._last_output[block]
            command[block] = _cap(previous+_cap(desired-previous, acceleration*dt), cap)
            if i == 0 and self.record_linear_trial:
                self.linear_trial = dict(distance_m=float(distance), available_m=float(available),
                    closing_mps=closing, braking_branch=closing is not None,
                    workpoint_velocity_feedback=angular_feedforward is not None, pre_cap_mps=correction.tolist(),
                    speed_cap_mps=float(cap), speed_capped=bool(np.linalg.norm(correction) > cap+1e-8),
                    slew_limited=bool(np.linalg.norm(desired-previous) > acceleration*dt+1e-8))
        self._last_output, self._last_now = command.copy(), now
        self._command_history.append((now, command.copy()))
        return command
