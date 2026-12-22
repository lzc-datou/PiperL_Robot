"""ROS-independent geometry and validation. No device I/O or joint interpolation."""
import math
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .cartesian_control import CartesianController, load_control_config, validate_control_config
from scripts.task.common.servo.kinematics import (
    JOINTS, HARDWARE_JOINT_SPEED_LIMITS, MAX_ZERO_FEEDBACK_TOLERANCE,
    MIT_ZERO_START_TOLERANCE, SERVO_MAX_EXPECTED_LATENCY_S, _zero_feedback_tolerance,
    validate_arm_mode, vector, joint_speed_limits, normalized_pose, pose_error, capped,
    tracking_twist, damped_joint_velocity, braking_limited_velocity,
    moving_reference_velocity, _dls_parameters, RobotModel, workspace_surface,
    surface_vertex_colors,
)


def gamepad_stop_buttons(msg, previous_sequence):
    """Apply safety edges even if DDS skipped the frame that first reported one."""
    press, release = msg.b_press_sequence, msg.lb_release_sequence
    if max(press, release) > msg.sequence:
        raise ValueError('手柄按键事件序号晚于当前输入')
    last = max(0, previous_sequence)
    return bool(msg.lb and release <= last), bool(msg.b or press > last)


def gamepad_sample_time(stamp, arrival, timeout):
    """Translate the publisher timestamp to monotonic time for the input lease."""
    age = time.time() - (stamp.sec + stamp.nanosec * 1e-9)
    if not -.01 <= age <= timeout:
        raise ValueError('手柄输入源时间已过期或无效')
    return arrival - max(0., age)


class FreshJoints:
    def __init__(self):
        self.q = None
        self.stamp = 0.
        self.received = 0.
        self.error = ''

    def update(self, names, positions, stamp, now=None):
        now = time.monotonic() if now is None else now
        try:
            if len(names) != len(set(names)) or len(names) != len(positions):
                raise ValueError('关节反馈格式错误')
            q = vector([positions[names.index(name)] for name in JOINTS], 6)
            if not math.isfinite(stamp) or stamp <= 0 or stamp < self.stamp:
                raise ValueError('关节反馈时间戳无效或倒退')
            if stamp > self.stamp:
                self.q, self.stamp, self.received = q, stamp, now
            self.error = ''
        except (ValueError, IndexError, TypeError) as exc:
            self.error = str(exc)

    def get(self, timeout, now=None, wall=None):
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        if self.error:
            raise ValueError(self.error)
        if self.q is None:
            raise ValueError('关节反馈缺失或超时，尚未收到有效关节角')
        elapsed, age = now-self.received, wall-self.stamp
        if elapsed > timeout or not -.1 <= age <= timeout:
            raise ValueError(f'关节反馈缺失或超时，接收间隔={elapsed*1000:.1f}ms，'
                             f'源时间年龄={age*1000:.1f}ms，时限={timeout*1000:.1f}ms')
        return self.q.copy()


def validate_trajectory(msg, actual, model, config, now):
    """Validate future knots; Guard checks real tracking on sampled commands.

    Future positions can legitimately be far from the current measurement while
    remaining within the configured speed and horizon. They are not current
    tracking errors. Retain actual in this interface for existing callers.
    """
    if list(msg.joint_names) != JOINTS or not msg.points:
        raise ValueError('Servo 输出缺少完整关节')
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if not now - config['command_timeout'] <= stamp <= now + .15:
        raise ValueError('Servo 输出时间戳超时')
    limits = joint_speed_limits(config)
    knot_limits = np.minimum(limits * 1.05, HARDWARE_JOINT_SPEED_LIMITS)
    segment_limits = np.minimum(limits * 1.2, HARDWARE_JOINT_SPEED_LIMITS)
    previous, previous_t = None, -1.
    for point in msg.points:
        q = model.check_joints(point.positions)
        t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        if not 0 <= t <= config['trajectory_horizon'] or t <= previous_t:
            raise ValueError('Servo 轨迹时间无效')
        if point.velocities:
            speed = np.abs(vector(point.velocities, 6))
            if np.any(speed > knot_limits):
                i = int(np.argmax(speed/knot_limits))
                raise ValueError(f'关节速度越限 J{i+1}：{speed[i]:.4f} rad/s，上限 {knot_limits[i]:.4f}')
        accelerations = getattr(point, 'accelerations', None)
        if accelerations:
            vector(accelerations, 6)
        if previous is not None:
            speeds = np.abs(q-previous)/(t-previous_t)
            if np.any(speeds > segment_limits):
                i = int(np.argmax(speeds/segment_limits))
                raise ValueError(f'相邻轨迹点速度越限 J{i+1}：{speeds[i]:.3f} rad/s，'
                                 f'允许 {segment_limits[i]:.3f} rad/s，点间隔 {(t-previous_t)*1000:.2f} ms')
        previous, previous_t = q, t


def validate_joint_plan(trajectory, actual, goal, model, config, speed_scale=1.0):
    """Check a complete p/v/a plan, including JTC quintic extrema; never edit it.

    The controller must be synchronized and stationary before execution. Requiring
    a zero-time first point avoids an implicit segment from an unknown controller
    state. Polynomial evaluation here is validation only, not command generation.
    """
    try:
        if not math.isfinite(speed_scale) or not 0 < speed_scale <= 1.:
            raise ValueError('规划速度比例无效')
        velocity_limits = joint_speed_limits(config, speed_scale)
        acceleration_limit = float(config['joint_acceleration']) * speed_scale
        max_duration = float(config.get('plan_max_duration', 120.))
        margin = float(config['joint_margin'])
        if (not all(math.isfinite(x) and x > 0 for x in
                    (acceleration_limit, max_duration)) or
                not math.isfinite(margin) or margin < 0):
            raise ValueError('规划限速或限位配置无效')
        names, points = list(trajectory.joint_names), trajectory.points
        if len(names) != 6 or set(names) != set(JOINTS) or len(points) < 2:
            raise ValueError('关节规划必须包含完整关节和至少两个轨迹点')
        order = [names.index(name) for name in JOINTS]
        actual, goal = model.check_joints(actual), model.check_joints(goal)
        knots = []
        for point in points:
            q = vector(point.positions, 6)[order]
            velocity = vector(point.velocities, 6)[order]
            acceleration = vector(point.accelerations, 6)[order]
            model.check_joints(q)
            duration = point.time_from_start
            if (not all(isinstance(x, (int, np.integer)) and not isinstance(x, bool)
                        for x in (duration.sec, duration.nanosec)) or
                    duration.sec < 0 or not 0 <= duration.nanosec < 1_000_000_000):
                raise ValueError('关节规划轨迹时间格式无效')
            t = duration.sec + duration.nanosec * 1e-9
            if (not math.isfinite(t) or t > max_duration or (knots and t <= knots[-1][0])):
                raise ValueError('关节规划轨迹时间无效或超出时长限制')
            if np.any(np.abs(velocity) > velocity_limits + 1e-8):
                raise ValueError('关节规划轨迹点速度越限')
            if np.max(np.abs(acceleration)) > acceleration_limit + 1e-8:
                raise ValueError('关节规划轨迹点加速度越限')
            knots.append((t, q, velocity, acceleration))
        if knots[0][0] > 1e-9:
            raise ValueError('关节规划首点必须从零时刻开始')
        if np.max(np.abs(knots[0][1] - actual)) > .005:
            raise ValueError('关节规划起点与实际反馈不一致')
        if np.max(np.abs(knots[-1][1] - goal)) > .003:
            raise ValueError('关节规划终点未到达目标')
        model.check_joints(knots[-1][1], margin)
        # Pinned MoveIt 2.12.4 TOTG getVelocity(0) uses the entire first
        # integration interval (DEFAULT_TIMESTEP=1 ms), not time-previous.time.
        # It therefore reports the interval-end velocity at the zero-time knot.
        # Permit at most one integration step of the scaled acceleration cap;
        # retain the supplied derivatives and check their full quintic below.
        # https://github.com/moveit/moveit2/blob/2.12.4/moveit_core/trajectory_processing/src/time_optimal_trajectory_generation.cpp#L820-L833
        if np.max(np.abs(knots[0][2])) > acceleration_limit * .001 + 1e-6:
            raise ValueError('关节规划首速度超出 TOTG 首段容差')
        if np.max(np.abs(knots[-1][2])) > 1e-6:
            raise ValueError('关节规划末速度必须为零')

        def extrema(coefficients):
            derivative = np.polynomial.polynomial.polyder(coefficients)
            roots = np.polynomial.polynomial.polyroots(derivative)
            times = [0., 1.]
            for root in roots:
                if abs(root.imag) <= 1e-7 and -1e-9 <= root.real <= 1. + 1e-9:
                    times.append(float(np.clip(root.real, 0., 1.)))
            values = np.polynomial.polynomial.polyval(times, coefficients)
            if not np.isfinite(values).all():
                raise ValueError('关节规划多项式数值无效')
            return np.min(values), np.max(values)

        for (t0, q0, v0, a0), (t1, q1, v1, a1) in zip(knots, knots[1:]):
            dt = t1 - t0
            if np.any(np.abs((q1 - q0) / dt) > velocity_limits + 1e-8):
                raise ValueError('关节规划相邻点隐含速度越限')
            # Quintic Hermite coefficients in normalized time s=(t-t0)/dt.
            c0, c1, c2 = q0, dt * v0, .5 * dt * dt * a0
            position_error = q1 - c0 - c1 - c2
            velocity_error = dt * v1 - c1 - 2. * c2
            acceleration_error = dt * dt * a1 - 2. * c2
            coefficients = np.stack((c0, c1, c2,
                10. * position_error - 4. * velocity_error + .5 * acceleration_error,
                -15. * position_error + 7. * velocity_error - acceleration_error,
                6. * position_error - 3. * velocity_error + .5 * acceleration_error))
            if not np.isfinite(coefficients).all():
                raise ValueError('关节规划多项式数值无效')
            for joint, polynomial in enumerate(coefficients.T):
                lower, upper = extrema(polynomial)
                if lower < model.lower[joint] - 1e-9 or upper > model.upper[joint] + 1e-9:
                    raise ValueError('关节规划多项式位置超出模型限位')
                velocity = np.polynomial.polynomial.polyder(polynomial) / dt
                if max(map(abs, extrema(velocity))) > velocity_limits[joint] + 1e-8:
                    raise ValueError('关节规划多项式速度越限')
                acceleration = np.polynomial.polynomial.polyder(velocity) / dt
                if max(map(abs, extrema(acceleration))) > acceleration_limit + 1e-8:
                    raise ValueError('关节规划多项式加速度越限')
        return float(knots[-1][0])
    except (AttributeError, TypeError, IndexError, KeyError, OverflowError, np.linalg.LinAlgError) as exc:
        raise ValueError('关节规划格式或数值无效') from exc


def load_config(path, control_path=None):
    import yaml
    path = Path(path).expanduser().resolve()
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError('任务配置必须是映射')
    selection = control_path if control_path not in (None, '') else data.get('control_config')
    explicit_control = selection not in (None, '')
    if explicit_control:
        if not isinstance(selection, (str, Path)):
            raise ValueError('control_config 必须是控制参数文件路径')
        selected = Path(selection).expanduser()
        selected = selected if selected.is_absolute() else path.parent/selected
    else:
        adjacent = path.with_name('control.yaml')
        selected = adjacent if adjacent.exists() else Path(__file__).with_name('config')/'control.yaml'
    selected = selected.resolve()
    control = load_control_config(selected)
    flat_settings = ('linear_speed', 'angular_speed', 'position_tolerance', 'orientation_tolerance')
    flat_gains = ('position_gain', 'orientation_gain')
    legacy = False
    if not explicit_control:
        for key in flat_settings:
            if key in data:
                control[key], legacy = data[key], True
        for key in flat_gains:
            if key in data:
                control['gains'][control['algorithm']][key], legacy = data[key], True
        control = validate_control_config(control)
    data['control'], data['control_config'] = control, str(selected)
    # Legacy task files remain loadable, but this retired setting has no effect.
    data.pop('max_joint_tracking_error', None)
    # Launch materializes this already-validated effective configuration only
    # when legacy flat overrides would otherwise be lost at the Node boundary.
    data['control_legacy_overrides'] = legacy
    data.update({key: control[key] for key in flat_settings})
    data.update({key: control['gains'][control['algorithm']][key] for key in flat_gains})
    for key, value in {'ready_joints': [0., 1.4, -1.2, .3, 1., 0.],
                       'prepare_on_singular_start': True, 'planning_time': 5.,
                       'plan_max_duration': 120., 'plan_settle_timeout': 5.,
                       'controller_sync_settle_time': .08,
                       'dls_damping': .02, 'dls_rotation_weight': .25,
                       'joint_velocity_limits': HARDWARE_JOINT_SPEED_LIMITS.tolist()}.items():
        data.setdefault(key, value)
    _dls_parameters(data)
    settle = data['controller_sync_settle_time']
    if (isinstance(settle, bool) or not isinstance(settle, (int, float)) or
            not math.isfinite(settle) or not .08 <= settle <= 1.):
        raise ValueError('controller_sync_settle_time 必须是 0.08 到 1 秒之间的有限数值')
    data['zero_feedback_tolerance'] = _zero_feedback_tolerance(
        data.get('zero_feedback_tolerance', MAX_ZERO_FEEDBACK_TOLERANCE))
    for key in ('rate', 'joint_speed', 'joint_acceleration', 'feedback_timeout', 'command_timeout',
                'trajectory_horizon',
                'ik_timeout', 'workspace_resolution', 'workspace_samples',
                'planning_time', 'plan_max_duration', 'plan_settle_timeout'):
        if not isinstance(data[key], (float, int)) or not math.isfinite(data[key]) or data[key] <= 0:
            raise ValueError(f'配置 {key} 必须是有限正数')
    hold_defaults = {
        'hold_position_tolerance': max(.003, data['position_tolerance']),
        'hold_orientation_tolerance': max(.02, data['orientation_tolerance']),
        'hold_joint_stability': .003,
        'hold_settle_time': .3,
    }
    for key, default in hold_defaults.items():
        value = data.setdefault(key, default)
        if (isinstance(value, bool) or not isinstance(value, (float, int)) or
                not math.isfinite(value) or value <= 0):
            raise ValueError(f'配置 {key} 必须是有限正数')
    if (data['hold_position_tolerance'] < data['position_tolerance'] or
            data['hold_orientation_tolerance'] < data['orientation_tolerance']):
        raise ValueError('保持位姿容差不能小于跟踪位姿容差')
    # Old task variants remain loadable; target displacement is no longer a fault limit.
    data.pop('max_position_error', None)
    data.pop('max_orientation_error', None)
    data.setdefault('lower_singularity_threshold', 17.)
    data.setdefault('hard_stop_singularity_threshold', 30.)
    low, hard = data['lower_singularity_threshold'], data['hard_stop_singularity_threshold']
    if not isinstance(low, (int, float)) or not isinstance(hard, (int, float)) or not 0 < low < hard < float('inf'):
        raise ValueError('奇异位形阈值必须有限且满足 0 < lower < hard_stop')
    if not 20 <= data['rate'] <= 200 or not 0 < data['default_speed_scale'] <= 1:
        raise ValueError('控制频率或速度比例无效')
    if not 0 < data['joint_margin'] < .2 or not 0 < data['workspace_alpha'] < 1:
        raise ValueError('限位余量或显示透明度无效')
    if not isinstance(data['fast_mode'], bool):
        raise ValueError('fast_mode 必须是布尔值')
    if not isinstance(data['prepare_on_singular_start'], bool):
        raise ValueError('prepare_on_singular_start 必须是布尔值')
    if any(isinstance(data[key], bool) for key in ('planning_time', 'plan_max_duration', 'plan_settle_timeout')):
        raise ValueError('规划时间配置必须是有限正数')
    if not isinstance(data['can_port'], str) or not data['can_port'].replace('_', '').replace('-', '').isalnum():
        raise ValueError('无效 CAN 接口名称')
    if not 1000 <= data['workspace_samples'] <= 500000 or not .01 <= data['workspace_resolution'] <= .1:
        raise ValueError('工作空间采样数量或分辨率无效')
    vector(data['initial_joints'], 6)
    vector(data['ready_joints'], 6)
    vector(data['tcp_offset'], 6)
    joint_speed_limits(data)
    return data
