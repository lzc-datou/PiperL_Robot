"""Position-first differential IK and per-task moving-target braking."""
import time

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from .joint_qp import constrained_jog


def normal_error(target, actual):
    """Shortest swing in the base frame, excluding roll about the tool axis."""
    start = Rotation.from_quat(actual[3:]).as_matrix()
    end = Rotation.from_quat(target[3:]).as_matrix()[:, 2]
    cross = np.cross(start[:, 2], end)
    sine = np.linalg.norm(cross)
    cosine = start[:, 2] @ end
    if sine < 1e-10:
        return np.zeros(3) if cosine > 0 else np.pi*start[:, 0]
    return cross*(np.arctan2(sine, cosine)/sine)


ROLL_LIMIT = np.deg2rad(15.)


def tool_roll(target, actual):
    """Signed swing-twist angle relative to the approved frame, not a drag-local zero."""
    relative = (Rotation.from_quat(target[3:]).inv()*Rotation.from_quat(actual[3:])).as_quat()
    if np.hypot(relative[2], relative[3]) < 1e-7:
        raise ValueError('工具轴反向，无法确定滚转参考')
    angle = 2.*np.arctan2(relative[2], relative[3])
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


def limit_marker_roll(velocity, jac, target, actual, horizon):
    """Bound the combined nominal and relief jog, allowing inward recovery."""
    z = Rotation.from_quat(actual[3:]).as_matrix()[:, 2]
    ref = Rotation.from_quat(target[3:]).as_matrix()[:, 2]
    roll = tool_roll(target, actual)
    rate = (z+ref) @ (jac[3:] @ velocity)/max(1e-10, 1.+z @ ref)
    if abs(rate) < 1e-10:
        return velocity
    room = ROLL_LIMIT-np.sign(rate)*roll
    return velocity*np.clip(room/(horizon*abs(rate)), 0., 1.)


def swing_target(target, actual):
    result = target.copy()
    result[3:] = (Rotation.from_rotvec(normal_error(target, actual)) *
                  Rotation.from_quat(actual[3:])).as_quat()
    return result


def stop_at_marker(jac, twist, target, actual, normal_only, config, reference):
    """Budget both tasks against the same joint acceleration, including feedforward."""
    error = np.r_[target[:3]-actual[:3], normal_error(target, actual) if normal_only else
                  (Rotation.from_quat(target[3:])*Rotation.from_quat(actual[3:]).inv()).as_rotvec()]
    weight = config['dls_rotation_weight']
    system = np.vstack((jac[:3], weight*jac[3:], config['dls_damping']*np.eye(6)))
    # Avoid relying on cancellation between translation and rotation.
    # They can reach their endpoints at different times.
    rhs = np.zeros((12, 2))
    rhs[:3, 0] = twist[:3]
    rhs[3:6, 1] = weight*twist[3:]
    rates = np.linalg.lstsq(system, rhs, rcond=None)[0]
    acceleration = config['joint_acceleration']
    delay = 3./config['rate'] + acceleration/config['control']['joint_jerk_limit']
    # At fraction f the travel time equivalent is f*delay + f²*peak/(2*A).
    # Reserve some acceleration for changes in the Jacobian and attitude
    # recovery as the wrist moves along a curved path.
    ramp = np.max(np.sum(abs(rates), axis=1))/(.75*acceleration)
    # Retain matching feedforward for short ramps only. Fade that credit
    # out completely when the stop takes four reaction windows or longer.
    credit = np.clip(2. - ramp/(2.*delay), 0., 1.)
    result = twist.copy()
    for part in (slice(3), slice(3, 6)):
        v = twist[part]
        if v @ v < 1e-14:
            continue
        travel = max(0., error[part] @ v)/(v @ v)
        fraction = 2.*travel/(delay + np.sqrt(delay**2 + 2.*ramp*travel))
        matching = np.clip(reference[part] @ v/(v @ v), 0., 1.)
        result[part] *= min(1., fraction + credit*matching)
    return result


def brake_drag(jac, twist, actual, approved, predicted, reference, config):
    """Reserve only co-directed, stoppable feedforward on a moving 5-D marker."""
    matched = np.zeros(6)
    for block in (slice(3), slice(3, 6)):
        v = twist[block]
        if v @ v > 1e-14:
            matched[block] = v*np.clip((v @ reference[block])/(v @ v), 0., 1.)
    if not np.any(matched):
        return stop_at_marker(jac, twist, approved, actual, True, config, np.zeros(6))
    relative = matched + stop_at_marker(jac, twist-matched, predicted, actual, True, config, np.zeros(6))
    ctrl = config['control']
    acceleration = config['joint_acceleration']
    # A five-dimensional task has no commanded tool-axis spin. A full
    # inverse near a wrist singularity can charge an arbitrary J6 speed
    # against translation. Estimate the required swing and translation only.
    axes = Rotation.from_quat(actual[3:]).as_matrix()[:, :2].T
    task = np.vstack((jac[:3], axes @ jac[3:]))
    rates, _, rank, _ = np.linalg.lstsq(task, np.r_[matched[:3], axes @ matched[3:]], rcond=1e-5)
    if rank < 5:
        return stop_at_marker(jac, twist, approved, actual, True, config, np.zeros(6))
    horizon = 1./config['rate'] + acceleration/ctrl['joint_jerk_limit'] + np.max(abs(rates))/(2.*acceleration)
    ratio = horizon*max(np.linalg.norm(matched[:3])/ctrl['linear_braking_distance'],
                        np.linalg.norm(matched[3:])/ctrl['angular_braking_distance'])
    if ratio <= 1.:
        return relative
    fraction = np.clip(ratio-1., 0., 1.)
    absolute = stop_at_marker(jac, twist, approved, actual, True, config, np.zeros(6))
    return relative + fraction**2*(3.-2.*fraction)*(absolute-relative)


def brake_components(request, reference, error, control, scale, delay):
    """Limit closing speed relative to a moving goal independently in each task."""
    if scale <= 0.:
        return np.zeros_like(request)
    result = request.copy()
    for block, kind in ((slice(3), 'linear'), (slice(3, 6), 'angular')):
        acceleration = control[kind+'_acceleration']
        if not acceleration:
            # No Cartesian slew constraint configured. Bound relative closing
            # speed using the configured braking distance and nominal speed.
            speed = scale*control[kind+'_speed']
            acceleration = speed**2/(2*control[kind+'_braking_distance']*scale)
        a = acceleration*scale
        velocity = request[block]
        norm = np.linalg.norm(velocity)
        if norm < 1e-10:
            continue
        axis = velocity/norm
        match = np.clip(reference[block] @ axis, 0., norm)
        distance = max(0., error[block] @ axis)
        cap = np.sqrt((a*delay)**2 + 2.*a*distance)-a*delay
        result[block] = axis*min(norm, match+cap)
    return result


def _secondary(primary, basis, angular, target, lower, upper, prior, damping):
    """Active-set QP in ker(Jp). Start feasible and retain equality at every step."""
    if not basis.shape[1]:
        return primary
    design = angular @ basis
    hessian = design.T @ design + damping**2*np.eye(basis.shape[1])
    rhs = design.T @ (target-angular @ primary) + damping**2*basis.T @ (prior-primary)
    normals = np.vstack((basis, -basis))
    room = np.maximum(0., np.r_[upper-primary, primary-lower])
    x = np.zeros(len(rhs))
    active = []
    for _ in range(16):
        gradient = rhs-hessian @ x
        if active:
            constraints = normals[active]
            kkt = np.block([[hessian, constraints.T],
                            [constraints, np.zeros((len(active), len(active)))]])
            solution = np.linalg.lstsq(kkt, np.r_[gradient, np.zeros(len(active))], rcond=1e-10)[0]
            direction, multipliers = solution[:len(x)], solution[len(x):]
        else:
            direction = np.linalg.solve(hessian, gradient)
        if np.linalg.norm(direction) < 1e-9:
            if not active or multipliers.min() >= -1e-10:
                return primary+basis @ x
            active.pop(int(np.argmin(multipliers)))
            continue
        change = normals @ direction
        fractions = np.divide(room-normals @ x, change, out=np.full_like(room, np.inf), where=change>1e-10)
        fractions[active] = np.inf
        hit = int(fractions.argmin())
        fraction = np.clip(fractions[hit], 0., 1.)
        x += fraction*direction
        if fraction < 1.:
            active.append(hit)
    raise ValueError('姿态约束求解未收敛')


def hierarchy(jac, twist, lower, upper, prior, rotation, normal_only, damping, spin_target=0.):
    """Box-constrained least squares for translation, then tilt or full attitude."""
    fixed = upper-lower < 1e-10
    primary = np.clip(prior, lower, upper)
    free = ~fixed
    if not np.any(free):
        return primary
    translation = jac[:3, free]
    _, singular, vt = np.linalg.svd(translation, full_matrices=True)
    rank = np.count_nonzero(singular > 1e-7)
    residual = twist[:3]-jac[:3] @ primary
    delta = np.linalg.lstsq(translation, residual, rcond=1e-7)[0]
    lo, hi = lower[free]-primary[free], upper[free]-primary[free]
    if np.any(delta < lo) or np.any(delta > hi):
        fit = lsq_linear(translation, residual, bounds=(lo, hi), method='bvls', max_iter=24)
        if not fit.success:
            raise ValueError('位置约束求解未收敛')
        delta = fit.x
    primary[free] += delta
    basis = np.zeros((6, free.sum()-rank))
    basis[free] = vt[rank:].T
    angular, target = jac[3:], twist[3:]
    if normal_only:
        transverse = rotation[:, :2].T
        spin = rotation[:, 2] @ angular
        angular = np.vstack((transverse @ angular, .32*spin))
        target = np.r_[transverse @ target, .32*spin_target]
    return _secondary(primary, basis, angular, target, lower, upper, prior, damping)


class TaskPriority:
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.previous = np.zeros(6)
        self.metrics = {}

    def solve(self, jac, twist, rotation, lower, upper, config, scale, normal_only, moving_goal, actual, *, period=None):
        start = time.perf_counter()
        control = config['control']
        requested = twist.copy()
        if control['independent_braking'] and moving_goal is not None:
            _, predicted, reference = moving_goal
            angular = (normal_error(predicted, actual) if normal_only else
                       (Rotation.from_quat(predicted[3:])*Rotation.from_quat(actual[3:]).inv()).as_rotvec())
            delay = 1./config['rate'] + config['joint_acceleration']/control['joint_jerk_limit']
            requested = brake_components(twist, reference, np.r_[predicted[:3]-actual[:3], angular],
                                         control, scale, delay)
        # A zero spin request alone still permits cumulative roll under
        # saturation. Recover toward the initial frame outside a free band.
        spin_target = roll = 0.
        if normal_only:
            if self.anchor is None:
                self.anchor = rotation.copy()
            relative = Rotation.from_matrix(self.anchor.T @ rotation).as_quat()
            roll = 2.*np.arctan2(relative[2], relative[3])
            roll = np.arctan2(np.sin(roll), np.cos(roll))
            outside = roll-np.clip(roll, -np.deg2rad(6.), np.deg2rad(6.))
            spin_target = np.clip(-2.*outside, -.16, .16)
        marker_normal = normal_only and control.get('position_normal') and moving_goal is not None
        if marker_normal:
            roll = tool_roll(moving_goal[0], actual)
            spin_target = np.clip(-3.*roll, -.45, .45)
        # Vision and IK callbacks can delay a tick. Bound the rate against
        # elapsed time, never bank a long gap as extra acceleration credit.
        dt = 1./config['rate']
        if period is not None and 0. < period < config["command_timeout"]:
            dt = min(period, 2.*dt)
        step = config['joint_acceleration']*dt
        # A newly tighter braking or speed bound has precedence. The physical
        # jerk envelope is applied by Guard's moving average to the issued jog.
        prior = np.clip(self.previous, lower, upper)
        low = np.maximum(lower, prior-step)
        high = np.minimum(upper, prior+step)
        try:
            velocity = hierarchy(jac, requested, low, high, prior, rotation, normal_only,
                                 config['dls_damping']/config['dls_rotation_weight'], spin_target)
            coupled_ramp = False
            if normal_only and moving_goal is not None:
                # Strict translation at an infeasible acceleration can generate
                # large unrequested wrist motion. Ramp toward a feasible joint
                # vector together instead of spending the wrist on translation.
                spin = rotation[:, 2] @ jac[3:] @ velocity
                angular = rotation[:, :2].T
                tilt_miss = np.linalg.norm(angular @ (jac[3:] @ velocity-requested[3:]))
                if (abs(spin-spin_target) > .04 or (marker_normal and abs(roll) > np.deg2rad(3.))
                        or (not marker_normal and tilt_miss > .04)):
                    coupled_ramp = True
                    if marker_normal and control.get('adaptive_estimator'):
                        # A saturated wrist should not force translation to
                        # coast on release. Reallocate inside the existing
                        # acceleration box with a soft preference for roll.
                        weight = .12
                        system = np.vstack((jac[:3], weight*angular @ jac[3:],
                                            .035*rotation[:, 2] @ jac[3:], .012*np.eye(6)))
                        goal = np.r_[requested[:3], weight*angular @ requested[3:], .035*spin_target, .012*prior]
                        axis = Rotation.from_quat(moving_goal[0][3:]).as_matrix()[:, 2]
                        z = rotation[:, 2]
                        rate = (z+axis) @ jac[3:]/max(1e-8, 1.+z @ axis)
                        horizon = max(config['command_timeout'], config['trajectory_horizon'])
                        caps = np.maximum(0., ROLL_LIMIT-np.array([roll, -roll]))/horizon
                        velocity, _ = constrained_jog(system, goal, low, high, [rate, -rate], caps)
                    else:
                        system = np.vstack((jac[:3], .20*angular @ jac[3:],
                                            .30*rotation[:, 2] @ jac[3:], .02*np.eye(6)))
                        goal = np.r_[requested[:3], .20*angular @ requested[3:], .30*spin_target, .02*prior]
                        ideal = np.linalg.lstsq(system, goal, rcond=1e-7)[0]
                        delta = ideal-prior
                        ramp = prior+delta*min(1., step/max(np.max(abs(delta)), 1e-12))
                        ramp = np.clip(ramp, low, high)
                        if marker_normal:
                            velocity = ramp
                        else:
                            # A slow wrist need not delay all three position axes.
                            # Recover translation along the feasible segment toward
                            # the primary solution, limiting additional tilt/spin.
                            change = velocity-ramp
                            extra = np.linalg.norm(jac[3:] @ change)
                            velocity = ramp+change*min(1., .04/max(extra, 1e-12))
            if (not np.isfinite(velocity).all() or np.any(velocity < low-1e-8)
                    or np.any(velocity > high+1e-8)):
                raise ValueError('分层逆解越界')
            state = 'solved'
        except (ValueError, np.linalg.LinAlgError):
            velocity = np.clip(np.zeros(6), low, high)
            state = 'brake'
            coupled_ramp = False
        self.metrics = dict(state=state, coupled_ramp=coupled_ramp, solve_ms=(time.perf_counter()-start)*1000.,
                            roll_deg=float(np.rad2deg(roll)), task_request=requested.tolist(), achieved=(jac @ velocity).tolist(),
                            acceleration_limited=bool(np.any(abs(velocity-prior) >= step-1e-8)))
        return velocity, low, high
