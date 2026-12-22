"""Differential IK with per-direction joint travel and braking constraints."""
from dataclasses import dataclass
import time

import numpy as np
from scipy.optimize import lsq_linear

from .cartesian_control import TRACKING_MODES
from .kinematics import braking_limited_velocity, pose_error, damped_joint_velocity, joint_speed_limits, moving_reference_velocity
from .joint_velocity import MitBrake, coordinated_bounds
from .task_priority import normal_error, stop_at_marker
from ..joint_bounds import braking_speed
from .geometry import joint_boundary
from .qp import FiveAxisQP


@dataclass(frozen=True)
class StoppingEnvelope:
    lower: np.ndarray
    upper: np.ndarray
    braking: str
    hold: str


def stopping_envelope(q, model, config, *, reference=None, motion=(), j4_reserve=0.):
    """Estimate the remaining travel from measured and queued joint motion.

    Each motion sample is (position, velocity, remaining reaction time). Servo's
    acceleration filter can scale all braking accelerations together. Use the
    slowest stopping time for the whole velocity vector in that case.
    """
    lower = q if reference is None else np.minimum(q, reference)
    upper = q if reference is None else np.maximum(q, reference)
    acceleration, margin = config['joint_acceleration'], config['joint_margin']
    moving_threshold = config.get('hold_joint_stability', .003)/config.get('hold_settle_time', .30)
    reserve = np.zeros(6)
    reserve[3] = j4_reserve
    braking, hold = [], []
    for position, velocity, reaction_time in motion:
        stop_time = np.max(np.abs(velocity))/acceleration
        immediate = position + velocity*(.5*stop_time)
        if config.get('control', {}).get('hierarchical_ik'):
            brake = MitBrake(position, velocity, acceleration, config['control']['joint_jerk_limit'])
            immediate = position + .5*velocity*brake.duration
        elif j4_reserve and velocity[3]:
            # The MIT driver executes a jerk-limited stop on all axes together.
            brake = MitBrake(position, velocity, acceleration, config['control']['joint_jerk_limit'])
            immediate[3] = position[3] + .5*velocity[3]*brake.duration
        delayed = immediate + velocity*reaction_time
        lower, upper = np.minimum(lower, delayed), np.maximum(upper, delayed)
        moving = np.where(abs(velocity) >= moving_threshold, velocity, 0.)
        braking.extend(joint_boundary(delayed, model.lower, model.upper, margin+reserve, moving).split('、'))
        hold.extend(joint_boundary(immediate, model.lower, model.upper, reserve, moving).split('、'))
    return StoppingEnvelope(lower-reserve, upper+reserve, '、'.join(dict.fromkeys(filter(None, braking))),
                            '、'.join(dict.fromkeys(filter(None, hold))))


def reserve_normal_motion(velocity, jac, rotation, request, error, lower, upper, distance, horizon):
    """Balance the two errors only if translation-first IK would increase tilt.

    The distance to the board converts transverse angular residual to linear
    velocity at the observed point. A bounded least-squares fallback can
    trade some translation for correcting tilt before reaching the view edge.
    """
    transverse = rotation[:, :2].T
    tilt = transverse @ error
    residual = transverse @ (request[3:]-jac[3:] @ velocity)
    predicted = tilt+horizon*residual
    risk = np.linalg.norm(predicted)
    if (risk <= np.deg2rad(1.) or risk <= np.linalg.norm(tilt)+np.deg2rad(.2)
            or np.linalg.norm(transverse @ request[3:]) < np.deg2rad(3.)):
        return velocity
    free = upper-lower > 1e-10
    if not np.any(free):
        return velocity
    weight = distance*np.clip(risk/np.deg2rad(2.), .5, 1.)
    # Retain the primary solver's roll damping. Omitting spin from this
    # correction allows successive tilts to accumulate a camera rotation.
    spin = rotation[:, 2] @ jac[3:]
    system = np.vstack((jac[:3], weight*transverse @ jac[3:], distance*spin))
    goal = np.r_[request[:3], weight*transverse @ request[3:], 0.]
    # Solve for an increment, so locked coordinates remain unchanged.
    design = np.vstack((system[:, free], .02*np.eye(free.sum())))
    result = lsq_linear(design, np.r_[goal-system @ velocity, np.zeros(free.sum())],
                       bounds=((lower-velocity)[free], (upper-velocity)[free]), method='bvls', max_iter=24)
    if not result.success or not np.isfinite(result.x).all():
        return velocity
    candidate = velocity.copy()
    candidate[free] += result.x
    if abs(spin @ candidate) > abs(spin @ velocity)+1e-8:
        return velocity
    after = tilt+horizon*transverse @ (request[3:]-jac[3:] @ candidate)
    return candidate if np.linalg.norm(after) < risk-1e-6 else velocity


def brake_workpoint(jac, twist, predicted, actual, normal_only, config, feedforward):
    """Brake only the closing motion relative to a moving visual work point.

    The target may be exactly under the TCP at cruise speed. Only the
    co-directed part of the measured reference can be retained. At a stop,
    reversal or loss of feedforward the entire request must be stoppable.
    """
    matched = np.zeros(6)
    for block in (slice(3), slice(3, 6)):
        v = twist[block]
        norm2 = v @ v
        if norm2 > 1e-14:
            matched[block] = v*np.clip((v @ feedforward[block])/norm2, 0., 1.)
    return matched + stop_at_marker(jac, twist-matched, predicted, actual, normal_only,
                                    config, np.zeros(6))


def departure_cap(q, model, margin, acceleration, limits):
    if margin <= 0.:
        return np.inf
    room = min(q[1]-model.lower[1], model.upper[2]-q[2])
    if room >= margin:
        return np.inf
    return np.sqrt(2.*acceleration*margin)+np.clip(room/margin, 0., 1.)*np.max(limits)


def tracking_step(q, twist, model, config, scale, verified_joints=None, *, reference=None,
                  position_first=False, envelope=None, normal_axis=None, moving_goal=None, relief=None, priority=None,
                  view_distance=None, clearance=None, period=None, view_constraint=None, workspace=None,
                  report_ratio=True, movej_approach=False):
    # The five-axis QP solves directly from the TCP twist. Its nominal DLS
    # velocity is needed only for the legacy diagnostic ratio.
    five_axis = isinstance(priority, FiveAxisQP) and normal_axis is not None and moving_goal is not None
    nominal = None
    if report_ratio or not five_axis:
        nominal = damped_joint_velocity(q, twist, model, config, scale, normal_axis=normal_axis)
    if moving_goal is not None and priority is None:
        approved, predicted, feedforward = moving_goal
        jac = model.jacobian(q)
        reference_velocity = damped_joint_velocity(q, feedforward, model, config, scale, normal_axis=normal_axis)
        actual = model.pose(q)
        nominal = moving_reference_velocity(nominal, reference_velocity, jac, approved, actual,
                                            config, scale, predicted_goal=predicted)
        if not np.any(nominal):
            # A reversal in one component can exhaust the combined stopping
            # budget while the other component still reduces its own error.
            dp, dr = pose_error(approved, actual)
            linear = twist[:3] @ dp > 0. and np.linalg.norm(dp) > config['control']['position_tolerance']
            angular = twist[3:] @ dr > 0. and np.linalg.norm(dr) > config['control']['orientation_tolerance']
            if linear != angular:
                remaining = twist.copy()
                if linear:
                    remaining[3:] = 0.
                else:
                    remaining[:3] = 0.
                step = damped_joint_velocity(q, remaining, model, config, scale, normal_axis=normal_axis)
                nominal = braking_limited_velocity(step, jac, approved, actual, config)
        twist = jac @ nominal
    if not np.any(twist if nominal is None else nominal):
        if relief is not None:
            relief.idle('stationary')
        return np.zeros(6), 1.

    # Budget the current motion before allowing any additional outward speed.
    if envelope is None:
        envelope = stopping_envelope(q, model, config, reference=reference)
    q_low, q_high = envelope.lower, envelope.upper
    margin = config['joint_margin']
    low, high = model.lower+margin, model.upper-margin
    latency, acceleration = config['command_timeout'], config['joint_acceleration']
    limits = joint_speed_limits(config, scale)
    backward = np.minimum(limits, [braking_speed(d, acceleration, latency) for d in q_low-low])
    forward = np.minimum(limits, [braking_speed(d, acceleration, latency) for d in high-q_high])
    if verified_joints is not None:
        # Keep clearance for Servo smoothing. Taper it for an IK-verified
        # near-edge target and allow inward departure from a physical zero.
        low += np.clip((verified_joints-low)*.5, 0., margin)
        high -= np.clip((high-verified_joints)*.5, 0., margin)
        # At the folded PiPER-L start, local Cartesian descent may increase J3
        # even when the verified branch bends inward. J2 alone does not tell
        # us when the elbow has cleared its upper stop. Reserve positive J3
        # travel unless the approved branch actually requires it.
        if movej_approach:
            high[2] = min(high[2], max(0., verified_joints[2]))
        horizon = max(latency, config['trajectory_horizon'])
        backward = np.minimum(backward, np.maximum(0., q_low-low)/horizon)
        forward = np.minimum(forward, np.maximum(0., high-q_high)/horizon)

    if config['control'].get('hierarchical_ik'):
        previous = priority.previous if priority is not None else np.zeros(6)
        lo, hi = coordinated_bounds(q_low-low, high-q_high, previous, limits, acceleration,
                                    config['control']['joint_jerk_limit'], 1./config['rate'])
        backward, forward = np.minimum(backward, -lo), np.minimum(forward, hi)

    ratio = 1.
    if nominal is not None:
        available = np.where(nominal < 0., backward, forward)
        ratio = float(np.min(np.divide(available, abs(nominal), out=np.ones(6), where=nominal != 0.)))
    jac = model.jacobian(q)
    velocity = nominal
    if priority is not None:
        actual = model.pose(q)
        if moving_goal is not None:
            # The approved observation is stamped at exposure. Use the same
            # age-compensated work point as feedback, without a second lead.
            _, predicted, feedforward = moving_goal
            twist = brake_workpoint(jac, twist, predicted, actual, normal_axis is not None,
                                    config, feedforward)
        if five_axis:
            if relief is not None and (envelope.braking or envelope.hold):
                relief.idle('braking')
                relief = None
            if config['control'].get('joint_command_mode') in TRACKING_MODES:
                cap = departure_cap(q, model, margin, acceleration, limits)
                forward, backward = np.minimum(forward, cap), np.minimum(backward, cap)
            velocity = priority.solve_five_axis(jac, twist, actual, -backward, forward,
                (q_low-low, high-q_high), config, scale, period, relief, clearance, view_constraint, workspace,
                reference_error=reference-q if movej_approach and reference is not None else None)
            return velocity, min(1., ratio)
        rotation = model.transforms(q)[0][:3, :3]
        velocity, lower, upper = priority.solve(jac, twist, rotation, -backward, forward, config,
                                                scale, normal_axis is not None, moving_goal, actual, period=period)
        if (view_distance and normal_axis is not None and moving_goal is not None
                and priority.metrics['state'] == 'solved' and not priority.metrics.get('coupled_ramp')):
            started = time.perf_counter()
            adjusted = reserve_normal_motion(
                velocity, jac, rotation, np.asarray(priority.metrics['task_request']),
                normal_error(moving_goal[1], actual), lower, upper, view_distance,
                config['command_timeout'])
            priority.metrics['normal_reserve'] = adjusted is not velocity
            velocity = adjusted
            priority.metrics['achieved'] = (jac @ velocity).tolist()
            priority.metrics['solve_ms'] += 1000.*(time.perf_counter()-started)
        if priority.metrics['state'] != 'solved' and relief is not None:
            relief.idle('braking')
            relief = None
    elif ratio < 1. and (verified_joints is not None or reference is not None):
        lower, upper = -backward, forward.copy()
        if verified_joints is not None:
            # Prefer departure toward the verified joint branch at a physical
            # edge. A zero-margin joint may otherwise remain stuck at zero.
            inward = np.minimum(abs(verified_joints-q)/horizon, np.max(abs(nominal)))
            toward_high = np.where(verified_joints > q, inward, 0.)
            toward_low = np.where(verified_joints < q, inward, 0.)
            lower = np.maximum(lower, np.minimum.reduce(
                [(low+1e-7-q)/horizon, toward_high, forward*.999999]))
            upper = np.minimum(upper, np.maximum.reduce(
                [(high-1e-7-q)/horizon, -toward_low, -backward*.999999]))
        free = upper > lower
        velocity = np.zeros(6)
        if np.any(free):
            angular_weight = config['dls_rotation_weight']
            weights = np.r_[np.ones(3), np.full(3, angular_weight)]
            desired = weights*twist
            damping = config['dls_damping']*np.eye(np.count_nonzero(free))

            def solve(weights):
                system = np.vstack((weights[:, None]*jac[:, free], damping))
                result = lsq_linear(system, np.r_[weights*twist, np.zeros(damping.shape[0])],
                                    bounds=(lower[free], upper[free]), method='bvls')
                step = np.zeros(6)
                if result.success:
                    step[free] = result.x
                return step

            velocity = solve(weights)
            if position_first and np.any(twist[:3]):
                translation_step = solve(weights*np.array([1., 1., 1., .35, .35, .35]))
                realized = jac @ translation_step
                # Prioritize translation only if it gains progress without
                # reversing the requested correction direction.
                if (realized[:3] @ twist[:3] > (jac[:3] @ velocity) @ twist[:3] and
                        realized[3:] @ twist[3:] >= -1e-10):
                    velocity = translation_step
            if (weights*(jac @ velocity)) @ desired <= 0.:
                velocity[:] = 0.

    if relief is not None and normal_axis is not None:
        if envelope.hold or envelope.braking or ratio < 1.:
            relief.idle('braking')
        else:
            # Proactive only. The existing constrained fallback and all stop
            # decisions retain precedence once the primary motion is limited.
            if priority is None:
                rotation = model.transforms(q)[0][:3, :3]
                lower, upper = -backward, forward
            velocity = relief.solve(velocity, jac, rotation, lower, upper,
                                    q_low-low, high-q_high, config, scale, clearance)
    linear, angular = np.split(jac @ velocity, 2)
    cartesian = config['control']
    factor = max(1., np.linalg.norm(linear) / (scale * cartesian['linear_speed']),
                 np.linalg.norm(angular) / (scale * cartesian['angular_speed']))
    if config['control'].get('joint_command_mode') in TRACKING_MODES and margin > 0.:
        # Limit departure speed near the measured J2 lower or J3 upper stop.
        factor = max(factor, np.max(np.abs(velocity))/departure_cap(q, model, margin, acceleration, limits))
    return velocity/factor, min(1., ratio)


def tracking_velocity(q, twist, model, config, scale, verified_joints=None):
    return tracking_step(q, twist, model, config, scale, verified_joints)[0]
