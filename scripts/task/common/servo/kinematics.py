"""ROS-independent geometry and validation. No device I/O or joint interpolation."""
import hashlib
import json
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .cartesian_control import CartesianController


JOINTS = [f'joint{i}' for i in range(1, 7)]
# PiPER-L user manual V1.1 (January 2025), section 1.2, maximum joint speeds:
# J1/J3 180, J2 195, J4/J5/J6 225 degrees/s. These are hardware ceilings,
# separate from the task's nominal speed and operator scaling.
# https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/fvtsoyfpewxeuy5v?singleDoc
HARDWARE_JOINT_SPEED_LIMITS = np.deg2rad([180., 195., 180., 225., 225., 225.])
HARDWARE_JOINT_SPEED_LIMITS.setflags(write=False)
MAX_ZERO_FEEDBACK_TOLERANCE = math.radians(.1)
MIT_ZERO_START_TOLERANCE = math.radians(1.)
SERVO_MAX_EXPECTED_LATENCY_S = .08


def _zero_feedback_tolerance(value):
    if (isinstance(value, bool) or not isinstance(value, (int, float, np.integer, np.floating)) or
            not math.isfinite(value) or not 0 <= value <= MAX_ZERO_FEEDBACK_TOLERANCE):
        raise ValueError('zero_feedback_tolerance 必须是 0 到 0.1° 之间的有限数值')
    return float(value)


def validate_arm_mode(values):
    # Official diagnostic OK also includes teach record/play/pause. Those are not Servo-ready.
    # After exiting drag-teach via the physical button, PiPER-L latches teach_status=2
    # (STOP_RECORDING) or 6 (TERMINATE_EXECUTION) even after returning to CAN mode (ctrl_mode=1, arm_status=0).
    try:
        normal = int(values['arm_status']) == 0 and int(values['teach_status']) in (0, 2, 6)
        control = int(values['ctrl_mode']) in (0, 1)  # standby or CAN command mode
    except (KeyError, ValueError, TypeError):
        raise ValueError('机械臂控制模式反馈无效')
    if not normal or not control:
        raise ValueError(f"机械臂模式未就绪：ctrl_mode={values['ctrl_mode']}（允许 0/1），"
                         f"arm_status={values['arm_status']}（需为 0）、"
                         f"teach_status={values['teach_status']}（允许 0/2/6）")


def vector(values, size):
    result = np.asarray(values, dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError(f'需要 {size} 个有限数值')
    return result


def joint_speed_limits(config, scale=1.):
    """Return each axis's nominal speed, capped by its PiPER-L hardware ceiling."""
    try:
        nominal = float(config['joint_speed'])
        limits = vector(config.get('joint_velocity_limits', HARDWARE_JOINT_SPEED_LIMITS), 6)
        if (not math.isfinite(nominal) or nominal <= 0 or
                not math.isfinite(scale) or not 0 < scale <= 1. or
                np.any(limits <= 0) or np.any(limits > HARDWARE_JOINT_SPEED_LIMITS)):
            raise ValueError('关节速度配置无效或超过 PiPER-L 官方各轴上限')
        return np.minimum(nominal, limits) * scale
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError('关节速度配置无效') from exc


def normalized_pose(values):
    p = vector(values, 7).copy()
    length = np.linalg.norm(p[3:])
    if length < 1e-8:
        raise ValueError('无效姿态四元数')
    p[3:] /= length
    return p


def pose_error(target, actual):
    target, actual = normalized_pose(target), normalized_pose(actual)
    rotation = Rotation.from_quat(target[3:]) * Rotation.from_quat(actual[3:]).inv()
    return target[:3] - actual[:3], rotation.as_rotvec()


def capped(value, maximum):
    norm = np.linalg.norm(value)
    return value * min(1., maximum / max(norm, 1e-12))


def tracking_twist(target, actual, config, scale):
    """Compatibility entry point for the independent controller's stateless P mode."""
    if not math.isfinite(scale) or not 0 < scale <= 1:
        raise ValueError('无效速度比例')
    settings = {key: config[key] for key in
                ('linear_speed', 'angular_speed', 'position_tolerance', 'orientation_tolerance')}
    settings.update(algorithm='p', gains={'p': {key: config[key] for key in
                    ('position_gain', 'orientation_gain')}})
    return CartesianController(settings).update(target, actual, now=0., target_time=0., speed_scale=scale)


def damped_joint_velocity(q, twist, model, config, scale=1., *, normal_axis=None):
    """Map a base-frame TCP twist to bounded joint velocities, without a trajectory.

    A fixed positive damping regularizes even a rank-deficient Jacobian; no
    condition-number threshold pauses or switches the command. Angular rows use
    a characteristic length (m/rad) to balance translation and rotation. The
    caller still validates fresh feedback and the complete target pose.

    These velocities enter official Servo's JOINT_JOG input. Its common output
    path retains collision scaling, joint bounds, velocity limits and smoothing:
    https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/moveit_servo/src/utils/command.cpp#L76-L130
    https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/moveit_servo/src/servo.cpp#L439-L506
    """
    q, twist = vector(q, 6), vector(twist, 6)
    damping, rotation_weight = _dls_parameters(config)
    limits = joint_speed_limits(config, scale)
    weights = np.array([1., 1., 1., rotation_weight, rotation_weight, rotation_weight])
    jacobian = np.asarray(model.jacobian(q), dtype=float)
    if jacobian.shape != (6, 6) or not np.all(np.isfinite(jacobian)):
        raise ValueError('雅可比矩阵必须为 6×6 有限数值')
    weighted_jacobian, weighted_twist = weights[:, None] * jacobian, weights * twist
    if normal_axis is not None:
        # Normal alignment constrains two angular degrees of freedom. Retain
        # a small roll penalty so the wrist can use redundancy without drift
        # being preferable to a solution with identical translation and tilt.
        axis = vector(normal_axis, 3)
        length = np.linalg.norm(axis)
        if length < 1e-12:
            raise ValueError('法向轴长度为零')
        axis = axis / length
        angular_weight = np.eye(3)-.85*np.outer(axis, axis)
        weighted_jacobian[3:] = angular_weight @ weighted_jacobian[3:]
        weighted_twist[3:] = angular_weight @ weighted_twist[3:]
    if not np.all(np.isfinite(weighted_jacobian)) or not np.all(np.isfinite(weighted_twist)):
        raise ValueError('阻尼逆解输入超出有限数值范围')
    try:
        u, singular_values, vt = np.linalg.svd(weighted_jacobian, full_matrices=False)
        # s / (s*s + lambda*lambda), written with hypot to avoid squaring
        # overflow/underflow. A zero singular value has exactly zero gain.
        denominator = np.hypot(singular_values, damping)
        gains = (singular_values / denominator) / denominator
        velocity = vt.T @ (gains * (u.T @ weighted_twist))
    except np.linalg.LinAlgError as exc:
        raise ValueError('阻尼逆解数值分解失败') from exc
    if not np.all(np.isfinite(velocity)):
        raise ValueError('阻尼逆解产生非有限关节速度')
    # A common factor preserves the solved joint direction; per-axis clipping
    # would introduce a different Cartesian direction at every active bound.
    ratio = float(np.max(np.abs(velocity) / limits))
    return velocity / max(1., ratio)


def braking_limited_velocity(velocity, jacobian, goal, actual, config):
    """Bound speed along the requested direction by remaining TCP travel.

    Parameterize the local path by its fastest joint (rad). A speed u needs
    u*T + u²/(2*A) travel to stop including a reaction and filter interval.
    """
    speed = float(np.max(abs(velocity)))
    if speed < 1e-12:
        return velocity
    direction = jacobian @ (velocity/speed)
    error = np.concatenate(pose_error(goal, actual))
    weight = config['dls_rotation_weight']
    direction[3:] *= weight
    error[3:] *= weight
    norm2 = float(direction @ direction)
    if norm2 < 1e-16:
        return np.zeros(6)
    distance = max(0., float(direction @ error)/norm2)
    acceleration = config['joint_acceleration']
    delay = 1./config['rate'] + acceleration/config['control']['joint_jerk_limit']
    cap = 2.*distance/(np.sqrt(delay*delay+2.*distance/acceleration)+delay)
    return velocity*min(1., cap/speed)


def moving_reference_velocity(command, reference, jacobian, goal, actual, config, scale, *, predicted_goal):
    """Only exempt target-matching motion while its stopping travel is short."""
    control = config['control']
    acceleration = config['joint_acceleration']
    stop_time = (1./config['rate'] + acceleration/control['joint_jerk_limit'] +
                 np.max(abs(reference))/(2.*acceleration))
    twist = jacobian @ reference
    travel_ratio = stop_time*max(np.linalg.norm(twist[:3])/control['linear_braking_distance'],
                                 np.linalg.norm(twist[3:])/control['angular_braking_distance'])
    # Blend back to absolute braking between one and two travel budgets.
    fraction = np.clip(2.-travel_ratio, 0., 1.)
    fraction = fraction*fraction*(3.-2.*fraction)
    # A damping or Cartesian rate limit may already request less speed
    # along this direction. Braking must never restore that removed speed.
    norm2 = float(reference @ reference)
    if norm2 > 1e-16:
        reference = reference*np.clip((command @ reference)/norm2, 0., 1.)
    velocity = reference+braking_limited_velocity(command-reference, jacobian, predicted_goal, actual, config)
    if fraction < 1.:
        absolute = braking_limited_velocity(command, jacobian, goal, actual, config)
        velocity = fraction*velocity+(1.-fraction)*absolute
    twist = jacobian @ velocity
    ratio = max(1., np.max(abs(velocity)/joint_speed_limits(config, scale)),
                np.linalg.norm(twist[:3])/(scale*control['linear_speed']),
                np.linalg.norm(twist[3:])/(scale*control['angular_speed']))
    return velocity/ratio


def _dls_parameters(config):
    values = []
    for key, default in (('dls_damping', .02), ('dls_rotation_weight', .25)):
        value = config.get(key, default)
        if (isinstance(value, bool) or not isinstance(value, (float, int, np.floating, np.integer)) or
                not math.isfinite(value) or value <= 0):
            raise ValueError(f'配置 {key} 必须是有限正数')
        values.append(float(value))
    return tuple(values)


class RobotModel:
    """URDF FK for the configured base→TCP chain; workspace is position-only."""
    def __init__(self, urdf, base='base_link', tip='tcp_link', *, tip_offset=None):
        root = ET.fromstring(urdf)
        self.mit_zero_start_until = np.zeros(2)  # J2 and J3, independently
        self.link_names = [link.get('name') for link in root.findall('link')]
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], tip
        while link != base:
            j = by_child[link]
            chain.append(j)
            link = j.find('parent').get('link')
        self.chain, self.lower, self.upper = [], np.zeros(6), np.zeros(6)
        names = []
        for j in reversed(chain):
            kind, name = j.get('type'), j.get('name')
            origin = j.find('origin')
            xyz = [0., 0., 0.] if origin is None else list(map(float, origin.get('xyz', '0 0 0').split()))
            rpy = [0., 0., 0.] if origin is None else list(map(float, origin.get('rpy', '0 0 0').split()))
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
            transform[:3, 3] = xyz
            axis, index = None, None
            if kind != 'fixed':
                if kind != 'revolute' or name not in JOINTS:
                    raise ValueError(f'不支持的关节: {name}/{kind}')
                index = JOINTS.index(name)
                names.append(name)
                limit = j.find('limit')
                self.lower[index], self.upper[index] = float(limit.get('lower')), float(limit.get('upper'))
                axis = vector(list(map(float, j.find('axis').get('xyz').split())), 3)
                axis /= np.linalg.norm(axis)
            self.chain.append((transform, axis, index))
        if set(names) != set(JOINTS):
            raise ValueError('模型必须包含完整的 joint1…joint6')
        if tip_offset is not None:
            offset = vector(tip_offset, 6)
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler('xyz', offset[3:]).as_matrix()
            transform[:3, 3] = offset[:3]
            self.chain.append((transform, None, None))
        self.radius = sum(np.linalg.norm(t[:3, 3]) for t, _, _ in self.chain)

    def check_joints(self, q, margin=0.):
        q = vector(q, 6)
        violations = self._bound_violations(q, self.lower + margin, self.upper - margin)
        if violations:
            self._raise_bounds(violations)
        return q

    @staticmethod
    def _bound_violations(q, lower, upper):
        violations = []
        for name, value, low, high in zip(JOINTS, q, lower, upper):
            if value < low or value > high:
                side = 'lower' if value < low else 'upper'
                violations.append(dict(joint=name, value=float(value), lower=float(low),
                    upper=float(high), delta=float(low-value if side == 'lower' else value-high), side=side))
        return violations

    @staticmethod
    def _raise_bounds(violations):
        details = '；'.join(
            f'{v["joint"]}: {math.degrees(v["value"]):.6f}° '
            f'不在 [{math.degrees(v["lower"]):.6f}°, {math.degrees(v["upper"]):.6f}°]，'
            f'越界 {math.degrees(v["delta"]):.6f}°' for v in violations)
        raise ValueError('关节角超出模型限位：' + details)

    def joint_bound_violations(self, q):
        """Describe hard-bound violations without changing the measured joints."""
        return self._bound_violations(vector(q, 6), self.lower, self.upper)

    def observe_mit_zero_start(self, q, state, now):
        # Arm only from a stationary-task state near factory zero. Starting the
        # clock once prevents later crossings of zero from renewing the window.
        for index, angle in enumerate(q[1:3]):
            if abs(angle) > MIT_ZERO_START_TOLERANCE or state in ('fault', 'holding', 'paused'):
                self.mit_zero_start_until[index] = 0.
            elif state == 'idle':
                self.mit_zero_start_until[index] = math.inf
            elif state == 'running' and self.mit_zero_start_until[index] == math.inf:
                self.mit_zero_start_until[index] = now + .5

    def check_feedback(self, q, zero_tolerance=0.):
        """Accept only narrow J2/J3 zero-edge feedback error, preserving raw q.

        This classifies measurements. Targets and command trajectories must use
        check_joints(); an accepted measurement alone never authorizes motion.
        """
        q = vector(q, 6)
        tolerance = _zero_feedback_tolerance(zero_tolerance)
        now = time.monotonic()
        blocked = []
        for violation in self.joint_bound_violations(q):
            lower_zero = (violation['joint'] == 'joint2' and violation['side'] == 'lower' and
                          math.isclose(violation['lower'], 0., abs_tol=1e-9))
            upper_zero = (violation['joint'] == 'joint3' and violation['side'] == 'upper' and
                          math.isclose(violation['upper'], 0., abs_tol=1e-9))
            allowance = tolerance
            if tolerance and (lower_zero or upper_zero) and now < self.mit_zero_start_until[0 if lower_zero else 1]:
                allowance = MIT_ZERO_START_TOLERANCE
            if not ((lower_zero or upper_zero) and violation['delta'] <= allowance):
                blocked.append(violation)
        if blocked:
            self._raise_bounds(blocked)
        return q

    def planning_joints(self, q, zero_tolerance=0.):
        """Build a bounded planning reference without modifying measured joints.

        Only the explicitly accepted J2/J3 zero-edge measurement deviations
        may be normalized to their exact model boundary. This reference is not
        feedback, calibration, a motion command, or a relaxation of path bounds.
        """
        reference = self.check_feedback(q, zero_tolerance).copy()
        if reference[1] < self.lower[1]:
            reference[1] = self.lower[1]
        if reference[2] > self.upper[2]:
            reference[2] = self.upper[2]
        return self.check_joints(reference)

    def transforms(self, q):
        q = np.atleast_2d(q)
        out = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
        for origin, axis, index in self.chain:
            out = out @ origin
            if index is not None:
                rot = np.broadcast_to(np.eye(4), out.shape).copy()
                rot[:, :3, :3] = Rotation.from_rotvec(q[:, index, None] * axis).as_matrix()
                out = out @ rot
        return out

    def pose(self, q):
        result = self.transforms(vector(q, 6))[0]
        return np.r_[result[:3, 3], Rotation.from_matrix(result[:3, :3]).as_quat()]

    def kinematics_sha256(self):
        """Identify the FK geometry across equivalent standalone and expanded URDFs."""
        def components(values):
            # Ignore insignificant differences in floating-point transforms.
            return [round(float(value) * 10**12) for value in values.flat]

        geometry = [(index, components(origin), None if axis is None else components(axis))
                    for origin, axis, index in self.chain]
        return hashlib.sha256(json.dumps(geometry, separators=(',', ':')).encode('ascii')).hexdigest()

    def jacobian(self, q):
        """Return the 6×6 TCP geometric Jacobian in the base frame (linear, angular)."""
        q = vector(q, 6)
        transform = np.eye(4)
        origins, axes = np.zeros((6, 3)), np.zeros((6, 3))
        for origin, axis, index in self.chain:
            transform = transform @ origin
            if index is not None:
                origins[index] = transform[:3, 3]
                axes[index] = transform[:3, :3] @ axis
                rotation = np.eye(4)
                rotation[:3, :3] = Rotation.from_rotvec(q[index] * axis).as_matrix()
                transform = transform @ rotation
        linear = np.cross(axes, transform[:3, 3] - origins)
        return np.vstack((linear.T, axes.T))

    def condition_number(self, q):
        """Return the unweighted geometric-Jacobian condition number, or infinity."""
        singular_values = np.linalg.svd(self.jacobian(q), compute_uv=False)
        if singular_values[-1] <= 1e-12 * max(1., singular_values[0]):
            return float('inf')
        return float(singular_values[0] / singular_values[-1])

    def workspace_surface(self, samples, resolution):
        # Low-discrepancy samples cover joint limits more evenly than IID sampling.
        from scipy.stats import qmc
        q = qmc.Sobol(6, scramble=True, seed=7).random_base2(int(math.ceil(math.log2(samples))))[:samples]
        points = self.transforms(qmc.scale(q, self.lower, self.upper))[:, :3, 3]
        return workspace_surface(points, resolution)


def workspace_surface(points, resolution, max_faces=20000):
    """Smooth sampled occupancy, then extract only its boundary (not a convex hull).

    This is an approximate position envelope, never a reachability/authorization test.
    A bounded triangle count keeps both rendering and marker picking inexpensive.
    """
    from scipy.ndimage import gaussian_filter
    from skimage.measure import marching_cubes
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError('工作空间采样点无效')
    if not math.isfinite(resolution) or resolution <= 0 or max_faces < 100:
        raise ValueError('工作空间曲面参数无效')
    for _ in range(16):
        origin = np.floor(points.min(axis=0)/resolution)*resolution - 3*resolution
        cells = np.floor((points-origin)/resolution).astype(int)
        shape = tuple(cells.max(axis=0)+4)
        if np.prod(shape) > 4_000_000:
            resolution *= 1.25
            continue
        occupied = np.zeros(shape, dtype=np.float32)
        occupied[tuple(cells.T)] = 1.
        field = gaussian_filter(occupied, sigma=1., mode='constant')
        # Fixed occupancy threshold, independent of sampling density per occupied cell.
        level = .35
        if field.max() <= level:
            resolution *= 1.25
            continue
        vertices, faces, _, _ = marching_cubes(field, level, spacing=(resolution,)*3,
                                              allow_degenerate=False)
        if len(faces) <= max_faces:
            # Samples occupy cells centred at index+0.5, not at their lower corners.
            return vertices[faces].astype(float) + origin + .5*resolution, resolution
        resolution *= 1.25
    raise ValueError('无法生成有界工作空间曲面')


def surface_vertex_colors(triangles):
    """Smooth baked shading avoids RViz's per-triangle lighting on a translucent shell."""
    vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = indices.reshape(-1, 3)
    normals = np.zeros_like(vertices)
    face_normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    for corner in range(3):
        np.add.at(normals, faces[:, corner], face_normals)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    light = np.array([.4, -.5, .8]); light /= np.linalg.norm(light)
    shade = .65 + .35 * np.abs(normals @ light)
    return shade[indices, None] * np.array([.16, .95, .45])


