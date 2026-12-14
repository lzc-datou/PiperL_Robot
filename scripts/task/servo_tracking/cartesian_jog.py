"""Cartesian jog steps and reference-frame transforms."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .core import SERVO_MAX_EXPECTED_LATENCY_S, joint_speed_limits


PATH_DIRECTION_TOLERANCE = .03


@dataclass
class JogLimits:
    braking_s: float = 0.
    speed_fraction: float = 1.
    limiting_joint: int = 0
    bound_direction: int = 0
    constraint: str = ''
    acceleration_dt: float | None = None


def base_twist(twist, tool_rotation, frame, work_rotation=None):
    components = np.asarray(twist, dtype=float).reshape(2, 3)
    if frame == 'tool':
        components = components @ tool_rotation.T
    elif frame == 'work':
        if work_rotation is None:
            raise ValueError('缺少已选工件坐标系')
        components = components @ work_rotation.T
    elif frame != 'base':
        raise ValueError('未知点动参考轴')
    return components.reshape(6)


def _ray_limit(offset, direction, low, high):
    """Largest s in [0,1] for low <= offset + s*direction <= high."""
    moving = np.abs(direction) > 1e-12
    if np.any((~moving) & ((offset < low - 1e-10) | (offset > high + 1e-10))):
        return None, 0
    if not moving.any():
        return 1., 0
    a = (low[moving] - offset[moving]) / direction[moving]
    b = (high[moving] - offset[moving]) / direction[moving]
    upper = np.maximum(a, b)
    index = int(np.argmin(upper))
    end = min(1., upper[index])
    if end + 1e-12 < max(0., np.max(np.minimum(a, b))):
        return None, 0
    joint = int(np.flatnonzero(moving)[index]) + 1
    return max(0., end), joint if end < 1. - 1e-8 else 0


def tangent_velocity(offset, direction, low, high):
    """Nearest to full progress on a signed tangent, including reversal braking."""
    moving = abs(direction) > 1e-12
    if not moving.any() or np.any(~moving & ((offset < low-1e-10) | (offset > high+1e-10))):
        return None
    a = (low[moving]-offset[moving])/direction[moving]
    b = (high[moving]-offset[moving])/direction[moving]
    lo, hi = np.max(np.minimum(a,b)), np.min(np.maximum(a,b))
    if lo > hi+1e-12:
        return None
    return offset + min(hi,max(lo,1.))*direction


def _transition_velocity(jacobian, inverse, correction, request, previous, target, low, high):
    """Blend feasible TCP velocities, subject to the joint acceleration box."""
    # At a reversal, the old velocity is still nonzero. Recompute its tangent
    # at the new pose instead of propagating a straight line in joint space.
    if not np.any(request[3:]):
        braking = tangent_velocity(inverse @ correction, inverse @ request, low, high)
        if braking is not None:
            return braking
    prior_twist = jacobian @ previous
    if np.any(request[:3]) and not np.any(request[3:]):
        prior_twist[3:] = correction[3:]
    start = inverse @ prior_twist
    blend, _ = _ray_limit(start, target - start, low, high)
    if blend is not None:
        return start + blend * (target - start)
    blend, _ = _ray_limit(previous, target - previous, low, high)
    return previous + (blend or 0.) * (target - previous)


def _translation_inverse(jacobian, weight, damping):
    """Solve TCP position first, then use its joint null space to track orientation."""
    def gains(values):
        # Only damp directions weaker than the configured characteristic length.
        regularizer = damping * np.maximum(0., 1. - (values / damping) ** 2)
        return values / (values ** 2 + regularizer ** 2)

    linear, angular = jacobian[:3], jacobian[3:]
    left, values, right = np.linalg.svd(linear, full_matrices=True)
    position_inverse = (right[:3].T * gains(values)) @ left.T
    rank = np.count_nonzero(values > values[0] * 1e-8)
    free = right[rank:].T
    left, values, right = np.linalg.svd(weight * angular @ free, full_matrices=False)
    orientation_inverse = (free @ right.T * gains(values)) @ left.T * weight
    return np.column_stack((position_inverse - orientation_inverse @ angular @ position_inverse,
                            orientation_inverse))


def rotation_velocity(jacobian, twist, config):
    """Keep the tool point stationary even when damping a weak wrist direction."""
    inverse = _translation_inverse(jacobian, config['dls_rotation_weight'], config['dls_damping'])
    desired = inverse @ twist
    angular = twist[3:]
    norm = np.linalg.norm(angular)
    if norm < 1e-12:
        return np.zeros(6)
    axis = angular / norm

    def aligned(v):
        actual = jacobian @ v
        progress = actual[3:] @ axis
        return (progress > 1e-8*norm and np.linalg.norm(actual[:3]) < 1e-9 and
                np.linalg.norm(actual[3:]-progress*axis) <= PATH_DIRECTION_TOLERANCE*progress)

    if aligned(desired):
        return desired
    # Damping must not turn an unattainable axis into a different gesture.
    # Retry along the exact ray. The speed and acceleration boxes set its scale.
    exact = np.linalg.lstsq(jacobian, twist, rcond=1e-7)[0]
    return exact if aligned(exact) else None


def rotation_step(model, reference, twist, previous, config, dt):
    """Keep angular path direction while ramping and use a midpoint tangent."""
    jac = model.jacobian(reference)
    desired = rotation_velocity(jac, twist, config)
    limits = joint_speed_limits(config)
    delta = config['joint_acceleration']*dt
    previous = np.clip(previous, -limits, limits)
    low, high = np.maximum(-limits, previous-delta), np.minimum(limits, previous+delta)
    if desired is None:
        return previous * max(0., 1.-delta/max(np.max(abs(previous)), 1e-12)), True
    zero = np.zeros(6)
    current = tangent_velocity(zero, desired, low, high)
    if current is None:
        # The previous tick may be a different gesture. Brake before turning.
        return previous * max(0., 1.-delta/max(np.max(abs(previous)), 1e-12)), False
    if np.max(abs(current))*dt > 1e-5:
        mid = model.jacobian(reference + .5*dt*current)
        refined = rotation_velocity(mid, twist, config)
        if refined is not None and refined @ desired > 0.:
            v = tangent_velocity(zero, refined, low, high)
            if v is not None:
                current = v
    return current, False


def _orientation_fraction(error, change, limit, fraction):
    """Largest requested fraction inside the angular error budget."""
    if np.linalg.norm(error + fraction * change) <= limit:
        return fraction
    length = np.linalg.norm(change)
    if length <= 1e-12:
        return 0.
    direction = change / length
    along = error @ direction
    transverse = error - along * direction
    remaining = limit ** 2 - transverse @ transverse
    if remaining < 0.:
        return 0.
    return float(np.clip((np.sqrt(remaining) - along) / length, 0., fraction))


def cartesian_step(model, reference, pose, request, correction, dt, config, previous, forecast, *, orientation_target=None, limit_velocity=None):
    """Scale the requested TCP twist along its ray; keep the holding correction independent."""
    weight = config['dls_rotation_weight']
    weights = np.array([1., 1., 1., weight, weight, weight])
    jacobian = model.jacobian(reference)
    correction_inverse = _translation_inverse(jacobian, weight, config['dls_damping'])
    inverse = correction_inverse
    mixed = bool(np.any(request[:3]) and np.any(request[3:]))
    if mixed:
        # The operator's tangent must preserve the selected axis. Damp the
        # holding correction separately, prioritizing tip position.
        inverse = np.linalg.pinv(jacobian * weights[:, None], rcond=1e-8) * weights
    drift = correction_inverse @ correction
    motion = inverse @ request
    request_norm = np.linalg.norm(weights * request)
    mismatch = jacobian @ motion - request
    initial = Rotation.from_matrix(pose[:3, :3])
    linear_speed = np.linalg.norm(request[:3])
    linear_axis = request[:3] / linear_speed if linear_speed else None
    if orientation_target is not None:
        goal_inverse = orientation_target.inv()
        orientation_error = (initial * goal_inverse).as_rotvec()
        orientation_limit = max(config['orientation_tolerance'], np.linalg.norm(orientation_error))
    elif linear_axis is not None:
        orientation_error = np.zeros(3)
        orientation_limit = config['orientation_tolerance']
    if linear_axis is not None and not mixed:
        reachable = np.linalg.norm(mismatch[:3]) <= 1e-9 + PATH_DIRECTION_TOLERANCE * linear_speed
    else:
        reachable = np.linalg.norm(weights * mismatch) <= 1e-9 + 1e-5 * request_norm
    forecast.constraint = ''
    forecast.limiting_joint = 0
    forecast.bound_direction = 0
    forecast.speed_fraction = 1.
    limits = joint_speed_limits(config)
    drift /= max(1., float(np.max(np.abs(drift) / limits)))
    fraction, joint = _ray_limit(drift, motion, -limits, limits)
    fraction = 0. if fraction is None or not reachable else fraction
    if not reachable:
        forecast.constraint = '方向不可达'
    elif joint:
        forecast.constraint = '关节速度'
        forecast.limiting_joint = joint
    acceleration = float(config['joint_acceleration'])
    if linear_axis is not None:
        # Include travel already committed before the next steerable knot and
        # during coordinated braking. A singular wrist must approach the held
        # orientation tolerance with enough room to slow down.
        horizon = SERVO_MAX_EXPECTED_LATENCY_S + dt
        if previous is not None:
            horizon += .5 * np.max(np.abs(previous)) / acceleration
        allowed = _orientation_fraction(orientation_error + horizon * (jacobian[3:] @ drift),
                                        horizon * mismatch[3:], orientation_limit, fraction)
        if allowed < fraction:
            fraction = allowed
            forecast.constraint, forecast.limiting_joint = '平移姿态容差', 0
    target = drift + fraction * motion
    if request_norm and fraction > 0. and np.max(np.abs(target)) * dt > 1e-5:
        # A constant tool speed on a curved joint path consumes acceleration even
        # before the operator changes speed. Keep braking authority near singularities.
        probe_dt = .5 * dt
        next_jacobian = model.jacobian(reference + probe_dt * target)
        curvature = inverse @ ((next_jacobian - jacobian) @ target) / probe_dt
        required = np.max(np.abs(curvature))
        if required > .5 * acceleration:
            fraction *= np.sqrt(.5 * acceleration / required)
            target = drift + fraction * motion
            forecast.constraint, forecast.limiting_joint = '路径加速度', int(np.argmax(np.abs(curvature))) + 1

    if limit_velocity is not None:
        _, bound, joint = limit_velocity(target)
        if bound < 1.:
            fraction *= bound
            drift, correction, target = bound * drift, bound * correction, bound * target
            forecast.constraint, forecast.limiting_joint = '关节制动距离', abs(joint)
            forecast.bound_direction = joint

    low, high = -limits, limits
    transitioning = False
    if previous is not None:
        # A measured knot derivative can reflect clock jitter within Guard's
        # segment envelope. The next velocity target still observes the nominal cap.
        previous = np.clip(previous, -limits, limits)
        delta = acceleration * (dt if forecast.acceleration_dt is None else min(dt, forecast.acceleration_dt))
        low, high = np.maximum(low, previous - delta), np.minimum(high, previous + delta)
        scale, _ = _ray_limit(drift, fraction * motion, low, high)
        if scale is None:
            target = _transition_velocity(jacobian, inverse, correction, request, previous, target,
                                          low, high)
            transitioning = True
        else:
            fraction *= scale
            target = drift + fraction * motion

    # Midpoint and endpoint FK also bound the interpolated chord. A Newton correction
    # using the same inverse removes second-order axis drift near a shoulder singularity.
    axis = weights * request / request_norm if request_norm else np.zeros(6)

    def check(velocity, expected, check_axis=True):
        segment = model.transforms(reference + np.array([[.5 * dt], [dt]]) * velocity)
        rotation = (Rotation.from_matrix(segment[-1, :3, :3]) * initial.inv()).as_rotvec()
        displacement = np.r_[segment[-1, :3, 3] - pose[:3, 3], rotation]
        residual = expected * dt - displacement
        path_ok = True
        if orientation_target is not None:
            attitudes = Rotation.from_matrix(segment[:, :3, :3])
            path_ok = path_ok and np.all((attitudes * goal_inverse).magnitude() <= orientation_limit + 1e-12)
        if linear_axis is not None:
            # Test the TCP line independently of the wrist error. Only subtract
            # the correction that the current Jacobian can actually deliver.
            actual = displacement[:3] - (jacobian[:3] @ drift) * dt
            direction = linear_axis
        else:
            actual = weights * (displacement - correction * dt)
            direction = axis
        if mixed and check_axis:
            angular_axis = request[3:] / np.linalg.norm(request[3:])
            angular_progress = rotation @ angular_axis
            path_ok = path_ok and angular_progress > 0. and (
                np.linalg.norm(rotation - angular_progress * angular_axis) <=
                PATH_DIRECTION_TOLERANCE * angular_progress + 1e-10)
        progress = np.dot(direction, actual)
        transverse = np.linalg.norm(actual - progress * direction)
        direction_ok = (not check_axis or not request_norm or
                        (progress > 0. and transverse <= max(2e-6 * weight, PATH_DIRECTION_TOLERANCE * progress)))
        return path_ok and direction_ok, residual

    if transitioning:
        ok, _ = check(target, jacobian @ target, False)
        forecast.speed_fraction = 0.
        return (target if ok else np.zeros(6)), False

    check_axis = bool(fraction > 0. and reachable)
    # Cap at the analytical speed/acceleration frontier first. Refine only if the
    # nonlinear segment violates the TCP constraints. Never accumulate discarded angles.
    def candidate(scale):
        velocity = drift + scale * motion
        expected = jacobian @ drift + scale * request
        ok, residual = check(velocity, expected, check_axis and scale > 0.)
        if not ok and scale > 0.:
            refined = velocity + inverse @ residual / dt
            if np.all(refined >= low - 1e-10) and np.all(refined <= high + 1e-10):
                ok, _ = check(refined, expected)
                if ok:
                    return refined, True
        return velocity, ok

    velocity, ok = candidate(fraction)
    if not ok:
        # The acceleration constraints also impose a minimum feasible fraction.
        min_fraction, _ = _ray_limit(drift + fraction * motion, -fraction * motion, low, high)
        lower = fraction * (1. - min_fraction) if min_fraction is not None else fraction
        best, valid = candidate(lower)
        upper = fraction
        for _ in range(10):
            middle = .5 * (lower + upper)
            trial, accepted = candidate(middle)
            if accepted:
                lower, best, valid = middle, trial, True
            else:
                upper = middle
        fraction, velocity = lower, best if valid else np.zeros(6)
        forecast.constraint, forecast.limiting_joint = '方向路径', 0
        if not valid:
            fraction = 0.
            if previous is not None and np.max(np.abs(previous)) > delta:
                # A previous tick can impose a nonzero minimum speed. Brake and
                # retry from the next admitted tail before declaring a direction blocked.
                brake = _transition_velocity(jacobian, inverse, correction, request, previous, drift,
                                             low, high)
                safe, _ = check(brake, jacobian @ brake, False)
                forecast.speed_fraction = 0.
                return (brake if safe else np.zeros(6)), False
    forecast.speed_fraction = float(fraction) if request_norm else 1.
    blocked = bool(request_norm and (not reachable or fraction <= 1e-10))
    return velocity, blocked
