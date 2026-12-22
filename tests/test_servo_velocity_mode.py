"""MIT command dynamics, validation, partial writes and motion lease."""
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import can
import numpy as np
import pytest
from sensor_msgs.msg import JointState
from pyAgxArm import PiperFW

from scripts.task.common.piper_l import create_piper_l, send_mit_reference
from scripts.task.servo_tracking.core import JOINTS
from scripts.task.servo_tracking.joint_velocity import JointVelocityFilter
from scripts.task.servo_tracking.velocity_driver import VelocityDriver


def test_velocity_bounds_on_irregular_ticks_and_reversals():
    rng = np.random.default_rng(43)
    f = JointVelocityFilter(1.5, 30.)
    t = np.cumsum(rng.uniform(.007, .015, 450))
    goal = np.sign(np.sin(t[:, None]*np.arange(1, 7)))
    v = np.array([f.update(s, g, .1) for s, g in zip(t, goal)])
    dt = np.diff(t)
    a = np.diff(v, axis=0)/dt[:, None]
    j = np.diff(a, axis=0)/(.5*(dt[1:]+dt[:-1])[:, None])
    assert abs(v).max() <= 1.+1e-10
    assert abs(a).max() <= 1.5+1e-9
    assert abs(j).max() <= 30.+1e-8
    with pytest.raises(ValueError):
        f.update(t[-1]+.2, goal[-1], .1)
    f.reset()
    np.testing.assert_array_equal(f.update(t[-1]+.3, goal[-1], .1), np.zeros(6))


def test_six_native_can_setpoints_and_explicit_stop():
    channel = uuid4().hex
    with can.Bus(interface='virtual', channel=channel) as bus:
        arm = create_piper_l(firmware_profile=PiperFW.V189, interface='virtual', channel=channel)
        arm.connect()
        try:
            send_mit_reference(arm, [0.,1.,-1.,-.5,.1,.2], [.05]*6, [10.]*6, [.8]*6)
            frames = []
            while (frame := bus.recv(.02)) is not None:
                frames.append((frame.arbitration_id, bytes(frame.data)))
            assert [i for i, _ in frames if i != 0x151] == list(range(0x15a, 0x160))
            assert all(data[1] == 6 and data[3] == 0xad for i,data in frames if i == 0x151)
        finally:
            arm.disconnect()


def test_sdk_rejects_invalid_vector_before_any_axis_is_written():
    arm = Mock()
    with pytest.raises(ValueError):
        send_mit_reference(arm, [0.]*5+[np.nan], [0.]*6, [10.]*6, [.8]*6)
    arm.move_mit.assert_not_called()


def driver_fixture():
    import time
    d = object.__new__(VelocityDriver)
    d.agx_arm = Mock()
    d.agx_arm.get_joint_angles.side_effect = lambda: SimpleNamespace(msg=[0.]*6, hz=200, timestamp=time.time())
    d.reference = d.brake = d.velocity_seen = None
    d.last_stamp = d.permit_stamp = 0.
    d.enable_flag = d.control_ready = d.control_enabled = True
    d.motors_ready_until = time.time()+3
    d.get_logger = Mock()
    d.fault_pub = Mock()
    d.count_publishers = lambda _: 1
    d._check_can_control = lambda: True
    d.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
    d.kp, d.kd = np.ones(6)*10, np.ones(6)*.8
    d.lower, d.upper = -np.ones(6)*3, np.ones(6)*3
    d.following_error, d.acceleration, d.jerk = .1, 1.5, 45.
    return d


@pytest.mark.parametrize('degrees,accepted', [(1., True), (1.01, False)])
def test_visual_zero_start_uses_legal_stationary_reference(degrees, accepted):
    d = driver_fixture()
    d.visual_zero_start = True
    d.lower[1], d.upper[2] = 0., 0.
    d.measured_position = lambda: np.deg2rad([0., -degrees, degrees, 0., 1.139, 0.])
    msg = JointState(name=JOINTS, position=np.deg2rad([0., 0., 0., 0., 1.139, 0.]).tolist(), velocity=[0.]*6)
    msg.header.stamp.sec = 10
    d.velocity_callback(msg)
    assert d.control_enabled == accepted
    assert d.agx_arm.move_mit.call_count == (6 if accepted else 0)


def test_partial_write_closes_gate_and_requests_damped_stop():
    d = driver_fixture()
    def send(i, *args):
        if i == 3:
            raise OSError('write failed')
    d.agx_arm.move_mit.side_effect = send
    msg = JointState(name=JOINTS, position=[0.]*6, velocity=[0.]*6)
    msg.header.stamp.sec = 10
    d.velocity_callback(msg)
    assert not d.control_enabled
    d.agx_arm.electronic_emergency_stop.assert_called_once()
    d.fault_pub.publish.assert_called_once()


def test_watchdog_and_old_permit():
    d = driver_fixture()
    d.permit_stamp = 10.
    msg = JointState(name=JOINTS, velocity=[.1]*6)
    msg.header.stamp.sec = 10
    VelocityDriver.velocity_callback(d, msg)
    d.agx_arm.move_mit.assert_not_called()
    d.velocity_seen = 0.
    VelocityDriver.velocity_watchdog(d)
    assert d.velocity_seen is None and not d.control_enabled


def test_guard_bounds_velocity_against_actual_joint_and_dispatches_only_after_checks():
    from rclpy.time import Time
    from scripts.task.servo_tracking.guard import Guard
    limit = np.ones(6)
    model = SimpleNamespace(lower=-limit, upper=limit, check_joints=lambda v: v)
    timestamps = iter([1, 10_000_001, 20_000_001])
    clock = SimpleNamespace(now=lambda: Time(nanoseconds=next(timestamps)))
    state = SimpleNamespace(get_clock=lambda: clock, config={'rate': 100, 'joint_speed': .5,
                            'joint_acceleration': 1.5, 'control': {'mit_following_error_rad':.1,'joint_jerk_limit':45.}}, model=model, real=False,
                            servo_code=None, velocity_stamp=None, velocity_filter=JointVelocityFilter(1.5, 45.),
                            output=Mock(), velocity_out=Mock())
    point = SimpleNamespace(velocities=[.2]*6)
    Guard.forward_velocity(state, SimpleNamespace(points=[point]), np.zeros(6))
    assert list(state.velocity_out.publish.call_args.args[0].velocity) == [0.]*6
    state.servo_code = 0
    Guard.forward_velocity(state, SimpleNamespace(points=[point]), np.zeros(6))
    packet = state.velocity_out.publish.call_args.args[0]
    assert all(0 < v < .2 for v in packet.velocity)
    np.testing.assert_allclose(state.output.publish.call_args.args[0].points[0].positions,
                               np.array(packet.velocity)/200)
    with pytest.raises(ValueError, match='跟随误差'):
        Guard.forward_velocity(state, SimpleNamespace(points=[point]), limit)
    assert state.velocity_out.publish.call_count == 2


def test_guard_identifies_crossing_joint_when_another_axis_sets_stop_duration():
    from rclpy.time import Time
    from scripts.task.servo_tracking.guard import Guard
    # J5 alone could stop in .02 rad. At J4's speed the common ramp cannot.
    v = np.array([0., 0., 0., 1.5, -.1, 0.])
    q = np.array([0., 0., 0., 0., -1.98, 0.])
    state = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=20_000_000)),
        config={'rate': 100, 'joint_speed': 2.4, 'joint_acceleration': 1.5,
                'control': {'mit_following_error_rad': .1, 'joint_jerk_limit': 45.}},
        model=SimpleNamespace(lower=-2*np.ones(6), upper=2*np.ones(6), check_joints=lambda x: x),
        real=False, servo_code=0, velocity_stamp=10_000_000, velocity_origin_ns=0,
        velocity_position=q, previous_velocity=v, velocity_filter=Mock(),
        output=Mock(), velocity_out=Mock())
    state.velocity_filter.update.return_value = v
    with pytest.raises(ValueError, match='速度制动距离到达关节边界.*J5 .*预计越界'):
        Guard.forward_velocity(state, SimpleNamespace(points=[SimpleNamespace(velocities=v)]), q)
    state.output.publish.assert_not_called()
    state.velocity_out.publish.assert_not_called()


def test_mit_mode_requires_explicit_selection_and_finite_jerk():
    from scripts.task.servo_tracking.cartesian_control import validate_control_config
    for cfg in ({'joint_jerk_limit': 45.}, {'joint_command_mode': 'mit_tracking'},
                {'joint_command_mode': 'mit_tracking', 'joint_jerk_limit': float('nan')}):
        with pytest.raises(ValueError):
            validate_control_config(cfg)


def test_guard_accepts_position_only_terminal_segment_and_marginal_overspeed():
    from rclpy.duration import Duration
    from scripts.task.servo_tracking.guard import terminal_joint_velocity
    config = {'joint_speed': 1.}
    def knot(t, x, v=()):
        return SimpleNamespace(positions=[x, 0., 0., 0., 0., 0.], velocities=v,
                               time_from_start=Duration(seconds=t).to_msg())
    msg = SimpleNamespace(points=[knot(.01, .2), knot(.03, .19)])
    np.testing.assert_allclose(terminal_joint_velocity(msg, config), [-.5, 0., 0., 0., 0., 0.])
    msg.points = [knot(.01, .2)]
    np.testing.assert_equal(terminal_joint_velocity(msg, config), np.zeros(6))
    msg.points = [knot(.01, .2, [1.04, .52, 0., 0., 0., 0.])]
    np.testing.assert_allclose(terminal_joint_velocity(msg, config), [1., .5, 0., 0., 0., 0.])
    for invalid in ([np.nan]*6, [1.]*5, [1.3]*6):
        msg.points = [knot(.01, .2, invalid)]
        with pytest.raises(ValueError):
            terminal_joint_velocity(msg, config)


def test_braking_cap_uses_remaining_travel_and_preserves_direction():
    from scripts.task.servo_tracking.core import braking_limited_velocity
    cfg = {'rate': 100., 'joint_acceleration': 1.5, 'dls_rotation_weight': .25,
           'control': {'joint_jerk_limit': 45.}}
    actual = np.array([0.,0.,0.,0.,0.,0.,1.])
    velocity = np.array([.3,.15,0.,0.,0.,0.])
    def limited(distance):
        goal = actual.copy()
        goal[:2] = [distance,distance/2]
        return braking_limited_velocity(velocity,np.eye(6),goal,actual,cfg)
    np.testing.assert_allclose(limited(1.), velocity)
    np.testing.assert_allclose(limited(-.01), np.zeros(6))
    v = limited(.005)
    assert 0 < v[0] < velocity[0]
    assert v[1] == pytest.approx(.5*v[0])


def test_position_only_trajectory_runs_through_guard_velocity_output():
    import time
    from rclpy.duration import Duration
    from rclpy.time import Time
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from scripts.task.servo_tracking.guard import Guard

    now = time.time_ns()
    clock = SimpleNamespace(now=lambda: Time(nanoseconds=now))
    cfg = {'rate': 100., 'joint_speed': 1., 'joint_acceleration': 1.5,
           'command_timeout': .2, 'trajectory_horizon': .3, 'control': {'mit_following_error_rad':.1,'joint_jerk_limit':45.}}
    model = SimpleNamespace(lower=-np.ones(6), upper=np.ones(6), check_joints=np.asarray)
    state = SimpleNamespace(get_clock=lambda: clock, get_logger=Mock(), config=cfg, model=model,
                            state='running', real=False, servo_code=0, velocity_stamp=None,
                            velocity_filter=JointVelocityFilter(1.5, 45.), health=lambda: np.zeros(6),
                            output=Mock(), velocity_out=Mock(), stop=Mock())
    state.forward_velocity = lambda m, actual: Guard.forward_velocity(state, m, actual)
    msg = JointTrajectory(joint_names=JOINTS)
    msg.header.stamp = clock.now().to_msg()
    msg.points = [JointTrajectoryPoint(positions=[x]*6, time_from_start=Duration(seconds=t).to_msg())
                  for x,t in [(0., .01), (.005, .02)]]
    Guard.on_trajectory(state, msg)
    now += 10_000_000
    Guard.on_trajectory(state, msg)
    assert len(state.velocity_out.publish.call_args.args[0].velocity) == 6
    assert all(v > 0 for v in state.velocity_out.publish.call_args.args[0].velocity)
    state.stop.assert_not_called()


def test_verified_motion_feedforward_survives_coincidence_and_expires():
    from scripts.task.servo_tracking.cartesian_control import CartesianController
    controller = CartesianController({'joint_command_mode': 'mit_tracking', 'joint_jerk_limit': 45.,
                                      'velocity_filter_time_constant': 0.})
    pose = np.array([0., 0., 0., 0., 0., 0., 1.])
    for i in range(6):
        t = i*.03
        pose[1] = .05*t
        measured = pose.copy()
        measured[1] += .05*.015
        output = controller.update(pose, measured, t+.015, t, 1.)
    assert output[1] == pytest.approx(.05)
    np.testing.assert_allclose(controller.tracking_goal, measured)
    np.testing.assert_allclose(controller.tracking_feedforward, output)
    for age in (.06, .101):
        controller.update(pose, pose, t+age, t, 1.)
    np.testing.assert_equal(controller.tracking_feedforward, np.zeros(6))
    np.testing.assert_equal(controller.tracking_goal, pose)
    controller.reset()
    for i, y in enumerate((0., .01, .01, .01)):
        pose[1] = y
        controller.update(pose, pose, 1.+i*.03, 1.+i*.03, 1.)
        np.testing.assert_equal(controller.tracking_feedforward, np.zeros(6))


def test_moving_reference_keeps_matching_speed_and_respects_requested_deceleration():
    from scripts.task.servo_tracking.cartesian_control import validate_control_config
    from scripts.task.servo_tracking.core import moving_reference_velocity
    config = {'rate': 100., 'joint_acceleration': 1.5, 'joint_speed': 1.,
              'dls_rotation_weight': .25,
              'control': validate_control_config({'joint_command_mode': 'mit_tracking', 'joint_jerk_limit': 45.})}
    pose = np.r_[np.zeros(6), 1.]
    velocity = np.array([.04, 0., 0., 0., 0., 0.])
    for factor in (1., .4, 0.):
        out = moving_reference_velocity(factor*velocity, velocity, np.eye(6), pose, pose, config, 1., predicted_goal=pose)
        np.testing.assert_allclose(out, factor*velocity)
    # A reference whose stopping travel far exceeds the budget cannot bypass braking.
    np.testing.assert_array_equal(moving_reference_velocity(6*velocity, 6*velocity, np.eye(6),
                                                            pose, pose, config, 1., predicted_goal=pose), np.zeros(6))


def test_mit_marker_uses_source_time_and_drops_expired_pose(monkeypatch):
    from visualization_msgs.msg import InteractiveMarkerFeedback
    from scripts.task.servo_tracking.node import Backend
    from scripts.task.servo_tracking import node
    monkeypatch.setattr(node.time, 'monotonic', lambda: 9.)
    state = SimpleNamespace(dragging=True, drag_client='test', update_target=Mock(),
                            config={'control': {'joint_command_mode': 'mit_tracking'}, 'command_timeout': .2},
                            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=3_000_000_000)))
    msg = InteractiveMarkerFeedback(marker_name='tcp_target', client_id='test',
                                    event_type=InteractiveMarkerFeedback.POSE_UPDATE)
    msg.header.frame_id = 'base_link'
    msg.header.stamp.sec, msg.header.stamp.nanosec = 2, 980_000_000
    Backend.on_marker(state, msg)
    state.update_target.assert_called_once_with(msg.pose, sample_time=pytest.approx(8.98))
    msg.header.stamp.sec = 1
    Backend.on_marker(state, msg)
    assert state.update_target.call_count == 1

def test_mit_fault_refuses_late_hold_and_gate_open_after_feedback_recovers():
    d = driver_fixture()
    d.velocity_seen = 1.
    d.velocity_fault('J2 disabled')
    for _ in range(2):
        hold = VelocityDriver._hold_position_callback(d, None, SimpleNamespace())
        assert not hold.success
        gate = VelocityDriver._control_gate_callback(d, SimpleNamespace(data=True), SimpleNamespace())
        assert not gate.success
    assert not d.control_enabled
    d.agx_arm.move_j.assert_not_called()
    d.agx_arm.move_js.assert_not_called()
    d.agx_arm.electronic_emergency_stop.assert_called_once()


def test_real_cpv_reaches_driver_initialization_and_ros_preflight():
    from scripts.task.servo_tracking.run import main
    from unittest.mock import patch

    with patch('scripts.task.servo_tracking.velocity_driver.AgxArmRosNode.__init__', return_value=None) as init:
        VelocityDriver()
        init.assert_called_once()
    with patch('ament_index_python.packages.get_package_share_directory',
               side_effect=RuntimeError('offline ROS preflight')):
        with pytest.raises(RuntimeError, match='offline ROS preflight'):
            main(['--mode', 'real', '--velocity-servo'])


def test_guard_stop_ack_cannot_clear_cpv_fault_or_resubmit_hold():
    from scripts.task.servo_tracking.guard import Guard
    s = SimpleNamespace(mit_fault_reason='J2 disabled', reason='驱动保持失败',
                        state='fault', stop_generation=7, hold=Mock())
    Guard.stop(s, '已停止')
    response = Guard.enable(s, SimpleNamespace(data=True), SimpleNamespace())
    assert not response.success and s.state == 'fault' and s.stop_generation == 7
    s.hold.call_async.assert_not_called()


@pytest.mark.parametrize('command,motor,permit', [
    (True, False, False), (False, True, False), (False, False, True),
    (True, True, True), (False, False, False),
])
def test_watchdog_reports_each_trigger(command, motor, permit):
    import time
    d = driver_fixture()
    d.velocity_seen = time.monotonic() - (.2 if command else 0)
    if motor:
        d.motors_ready_until = time.time() - .01
    d._check_can_control = lambda: not permit
    d.last_motor_diagnostics = (True, [('J2', time.time() - .05, 'false', '0', 'disabled')])
    VelocityDriver.velocity_watchdog(d)
    if not any((command, motor, permit)):
        d.fault_pub.publish.assert_not_called()
        return
    reason = d.fault_pub.publish.call_args.args[0].data
    for label, triggered in [('速度命令超时', command), ('电机就绪状态过期', motor), ('控制许可失效', permit)]:
        assert (label in reason) == triggered
    assert 'J2[反馈年龄=' in reason and 'enabled=false' in reason


def test_callback_reports_expired_command_and_invalid_motor_status():
    d = driver_fixture()
    d.motors_ready_until = 0.
    msg = JointState(name=JOINTS, velocity=[.1]*6)
    msg.header.stamp.sec = 9
    VelocityDriver.velocity_callback(d, msg)
    reason = d.fault_pub.publish.call_args.args[0].data
    assert '速度命令超时、电机就绪状态无效' in reason
    assert '当前命令年龄=1000.0ms' in reason
    d.agx_arm.move_mit.assert_not_called()


def test_driver_evidence_survives_guard_fault_arriving_first():
    from scripts.task.servo_tracking.guard import Guard
    d = SimpleNamespace(state='fault', reason='实机未使能', stop=Mock())
    msg = SimpleNamespace(data='电机就绪状态过期')
    Guard.velocity_fault(d, msg)
    Guard.velocity_fault(d, msg)
    assert d.reason == d.mit_fault_reason == '实机未使能；速度驱动中止：电机就绪状态过期'
    d.stop.assert_not_called()


@pytest.mark.parametrize('hold_first', [True, False])
def test_mit_stop_from_dec11_velocity_and_reopen(hold_first, monkeypatch):
    from scripts.task.servo_tracking import velocity_driver
    clock = [20.]
    monkeypatch.setattr(velocity_driver.time, 'monotonic', lambda: clock[0])
    driver = driver_fixture()
    driver._check_arm_ready = lambda: True
    position = np.deg2rad([0., 89.578, -60., -83.594, 0., 0.])
    # Last moving host command in the 20:45:35 CPV session.
    velocity = np.array([-.082462, .059634, -.143841, -.699838, -.124674, .437497])
    driver.measured_position = lambda: driver.reference[0]
    driver.reference = position, velocity
    hold = lambda: driver._hold_position_callback(None, SimpleNamespace())
    gate = lambda enabled: driver._control_gate_callback(SimpleNamespace(data=enabled), SimpleNamespace())
    first, second = (hold, lambda: gate(False)) if hold_first else (lambda: gate(False), hold)
    assert first().success
    brake = driver.brake
    assert second().success and driver.brake is brake
    assert not gate(True).success
    for elapsed in np.arange(0., brake.duration + .05, .01):
        clock[0] = 20. + elapsed
        driver.velocity_watchdog()
        q, v = driver.reference
        assert np.all((q-position)*velocity >= 0)
        assert np.all(v*velocity >= 0)
    np.testing.assert_array_equal(v, np.zeros(6))
    assert gate(True).success and driver.brake is brake
    before = driver.agx_arm.move_mit.call_count
    driver.velocity_watchdog()
    assert driver.agx_arm.move_mit.call_count == before + 6
    driver.agx_arm.move_j.assert_not_called()
    driver.agx_arm.move_js.assert_not_called()
    driver.agx_arm.electronic_emergency_stop.assert_not_called()


def test_guard_fault_overrides_ongoing_mit_hold():
    from scripts.task.servo_tracking.guard import Guard
    driver = driver_fixture()
    driver.reference = (np.zeros(6), np.zeros(6))
    driver.begin_brake()
    guard = SimpleNamespace(state='holding', real=True, velocity_filter=Mock(),
                            gamepad_mode=False, epoch=1, stop_generation=1, hold_pending=True,
                            stop_future=Mock(), stop_observer=Mock(), joint=None, velocity_stamp=None,
                            get_logger=lambda: Mock(), condition_snapshot=Mock(), request_pause=Mock(),
                            controller_hold=Mock(), feedback=Mock(), config={'feedback_timeout': .25}, gate=Mock(), hold=Mock(),
                            mit_abort=Mock())
    Guard.stop(guard, 'J2 越界', fault=True)
    guard.mit_abort.call_async.assert_called_once()
    guard.hold.call_async.assert_not_called()
    for _ in range(2):
        assert driver._abort_callback(None, SimpleNamespace()).success
        driver.velocity_watchdog()
        assert not driver._hold_position_callback(None, SimpleNamespace()).success
    driver.agx_arm.electronic_emergency_stop.assert_called_once()
    driver.agx_arm.move_mit.assert_not_called()


@pytest.mark.parametrize('speed,phase', [(0., '保持'), (.35, '制动')])
def test_mit_timeout_preserves_emergency_and_reports_phase(monkeypatch, speed, phase):
    driver = driver_fixture()
    driver.reference = (np.zeros(6), np.ones(6)*speed)
    clock = [10.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    driver.begin_brake()
    clock[0] += .105
    driver.velocity_watchdog()
    assert phase+'指令周期超时' in driver.mit_fault_reason
    assert '105.0ms' in driver.mit_fault_reason
    driver.agx_arm.electronic_emergency_stop.assert_called_once()
    driver.agx_arm.move_mit.assert_not_called()


def test_blocked_hold_write_faults_before_next_timer(monkeypatch):
    driver = driver_fixture()
    driver.reference = (np.zeros(6), np.zeros(6))
    clock = [10.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    driver.begin_brake()
    driver.write_reference = lambda *_: clock.__setitem__(0, 10.11)
    driver.velocity_watchdog()
    assert '保持写入超时' in driver.mit_fault_reason
    driver.agx_arm.electronic_emergency_stop.assert_called_once()


def test_closed_gate_hold_survives_executor_gap_without_advancing_motion(monkeypatch):
    # Only the ROS executor stalls. Motor feedback and the monotonic clock continue.
    driver = driver_fixture()
    driver.control_enabled = False
    driver.reference = (np.zeros(6), np.zeros(6))
    clock = [10.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    driver.write_reference = Mock()
    driver.begin_brake()
    clock[0] += .01
    driver.velocity_watchdog()
    for _ in range(7):
        clock[0] += .025
        driver._refresh_static_hold()
    assert driver.write_reference.call_count == 8
    for call in driver.write_reference.call_args_list:
        np.testing.assert_array_equal(call.args, np.zeros((2, 6)))
    driver.velocity_watchdog()
    driver.agx_arm.electronic_emergency_stop.assert_not_called()
    clock[0] += .11
    driver._refresh_static_hold()
    driver.agx_arm.electronic_emergency_stop.assert_called_once()
    assert '保持指令周期超时' in driver.mit_fault_reason


@pytest.mark.parametrize('reason', ['moving', 'open', 'fault', 'unwritten', 'tracking', 'disabled', 'stale'])
def test_hold_monitor_is_never_a_second_motion_source(monkeypatch, reason):
    driver = driver_fixture()
    driver.control_enabled = reason == 'open'
    driver.reference = (np.zeros(6), np.full(6, .15 if reason == 'moving' else 0.))
    clock = [10.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    driver.begin_brake()
    clock[0] += .01
    if reason != 'unwritten':
        driver.velocity_watchdog()
    if reason == 'fault':
        driver.mit_fault_reason = 'fault'
    if reason == 'tracking':
        driver.velocity_seen = clock[0]
    if reason == 'disabled':
        driver.enable_flag = False
    if reason == 'stale':
        driver.motors_ready_until = 0.
    driver.write_reference = Mock()
    clock[0] += .035
    driver._refresh_static_hold()
    driver.write_reference.assert_not_called()
    assert driver.agx_arm.electronic_emergency_stop.called == (reason in ('disabled', 'stale'))


def test_hold_thread_joins_and_never_restarts_after_abort():
    import threading
    driver = driver_fixture()
    driver.independent_hold = True
    driver.control_enabled = False
    driver.reference = (np.zeros(6), np.zeros(6))
    refreshed = threading.Event()
    driver.begin_brake()
    driver.velocity_watchdog()
    driver.write_reference = Mock(side_effect=lambda *_: refreshed.set())
    driver.start_hold_monitor()
    worker = driver._hold_thread
    try:
        assert refreshed.wait(.5)
        driver.velocity_fault('test abort')
        before = driver.write_reference.call_count
        driver._refresh_static_hold()
        assert driver.write_reference.call_count == before
    finally:
        driver.stop_hold_monitor()
    assert not worker.is_alive()
    driver.agx_arm.electronic_emergency_stop.assert_called_once()


def test_hold_monitor_yields_to_timer_and_does_not_duplicate_can_batch(monkeypatch):
    driver = driver_fixture()
    driver.control_enabled = False
    driver.reference = (np.zeros(6), np.zeros(6))
    clock = [10.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    driver.write_reference = Mock()
    driver._hold_thread = object()
    driver.begin_brake()
    clock[0] += .01
    driver.velocity_watchdog()
    clock[0] += .025
    driver._refresh_static_hold()
    clock[0] += .001
    driver.velocity_watchdog()
    assert driver.hold_refreshes == 1 and driver.write_reference.call_count == 2
    clock[0] += .01
    driver.velocity_watchdog()
    assert driver.write_reference.call_count == 3


def test_clock_step_does_not_suppress_mit_abort(monkeypatch):
    d = driver_fixture()
    d.velocity_seen, d.velocity_wall = 10., 1000.
    d.motors_ready_until = 1002.
    d._check_can_control = lambda: False
    monkeypatch.setattr('time.monotonic', lambda: 10.0076)
    monkeypatch.setattr('time.time', lambda: 1000.465394)
    VelocityDriver.velocity_watchdog(d)
    reason = d.fault_pub.publish.call_args.args[0].data
    assert '控制许可失效' in reason and '速度命令超时' not in reason
    assert '系统与单调时钟增量差=+457.8ms' in reason
    d.agx_arm.electronic_emergency_stop.assert_called_once_with()
    assert not d.control_enabled


def test_v189_mit_only_no_mode_selection():
    channel = uuid4().hex
    with can.Bus(interface='virtual', channel=channel) as bus:
        arm = create_piper_l(firmware_profile=PiperFW.V189, interface='virtual', channel=channel)
        arm.connect()
        try:
            assert arm.ARM_STATUS.ModeFeedback.MOVE_MIT == 6
            arm.set_auto_set_motion_mode_enabled(False)
            assert not arm.get_auto_set_motion_mode_enabled()
            send_mit_reference(arm, [0., 1., -1., 0., 0., 0.], [0.]*6, [10.]*6, [.8]*6)
            frames = []
            while (frame := bus.recv(.02)) is not None:
                frames.append(frame.arbitration_id)
            assert frames == list(range(0x15a, 0x160))
        finally:
            arm.disconnect()


def strict_driver():
    import time
    d = driver_fixture()
    d.mit_only = True
    d.control_enabled = False
    d._check_arm_ready = lambda: True
    d.agx_arm.ARM_STATUS.ModeFeedback.MOVE_MIT = 6
    d.agx_arm.get_auto_set_motion_mode_enabled.return_value = False
    d.agx_arm.get_arm_status.return_value = SimpleNamespace(timestamp=time.time(),
        msg=SimpleNamespace(ctrl_mode=1, mode_feedback=6, arm_status=0, err_code=0))
    return d


def test_mit_only_refuses_switch_and_position_fallback():
    d = strict_driver()
    status = d.agx_arm.get_arm_status.return_value
    status.msg.mode_feedback = 1
    assert not d._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace()).success
    status.msg.mode_feedback = 6
    status.timestamp -= 1.
    assert not d._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace()).success
    assert not d._hold_position_callback(None, SimpleNamespace()).success
    d._joint_states_callback(JointState(name=JOINTS, position=[0.]*6))
    d._emergency_stop_callback(None, SimpleNamespace())
    d.agx_arm.electronic_emergency_stop.assert_called_once()
    d.agx_arm.move_j.assert_not_called()
    d.agx_arm.move_js.assert_not_called()
    d.agx_arm.move_mit.assert_not_called()


def test_mit_only_resume_preserves_static_error_until_mode_loss():
    from scripts.task.servo_tracking.joint_velocity import BoundedVelocityFilter
    from rclpy.duration import Duration
    from rclpy.time import Time
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from scripts.task.servo_tracking.guard import Guard
    d = strict_driver()
    now = 10_000_000_000
    d.get_clock = lambda: SimpleNamespace(now=lambda: Time(nanoseconds=now))
    locked = np.array([0., 1.8177, -1., 0., 0., 0.])
    actual = locked.copy()
    actual[1] += .04
    d.measured_position = lambda: actual
    d.reference = locked.copy(), np.zeros(6)
    cfg = {'rate': 100., 'joint_speed': 1., 'joint_acceleration': 1.5,
           'command_timeout': .2, 'trajectory_horizon': .3,
           'control': {'mit_following_error_rad': .1, 'joint_jerk_limit': 45.}}
    for epoch in range(4):
        assert d._hold_position_callback(None, SimpleNamespace()).success
        assert not d._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace()).success
        d.velocity_watchdog()
        response = d._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace())
        assert response.success, response.message
        g = SimpleNamespace(mit_only=True, state='opening', epoch=epoch, stop=Mock(), enter_running=Mock(),
            real=True, servo_code=0, config=cfg, velocity_stamp=None, velocity_filter=BoundedVelocityFilter(1.5, 45.),
            get_clock=d.get_clock, count_publishers=lambda _: 1, output=Mock(), velocity_out=Mock(),
            model=SimpleNamespace(lower=d.lower, upper=d.upper, check_joints=np.asarray))
        g.velocity_out.get_subscription_count.return_value = 1
        Guard.opened(g, SimpleNamespace(result=lambda: response), epoch)
        g.enter_running.assert_called_once()
        now += 10_000_000
        msg = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
            positions=actual.tolist(), velocities=[0.]*6, time_from_start=Duration(seconds=.01).to_msg())])
        Guard.forward_velocity(g, msg, actual)
        packet = g.velocity_out.publish.call_args.args[0]
        np.testing.assert_array_equal(packet.position, locked)
        d.velocity_callback(packet)
        assert d.brake is None and d.control_enabled
        np.testing.assert_array_equal(d.reference[0], locked)
    d._hold_position_callback(None, SimpleNamespace())
    d.agx_arm.get_arm_status.return_value.msg.mode_feedback = 1
    d.velocity_watchdog()
    d.agx_arm.electronic_emergency_stop.assert_called_once()
    d.agx_arm.move_j.assert_not_called()
    d.agx_arm.move_js.assert_not_called()


def test_mit_only_reject_reseeding_from_sagged_joint():
    d = strict_driver()
    d.reference = np.zeros(6), np.zeros(6)
    actual = [0., .04, 0., 0., 0., 0.]
    d.measured_position = lambda: np.asarray(actual)
    d.begin_brake()
    d.velocity_watchdog()
    assert d._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace()).success
    packet = JointState(name=JOINTS, position=actual, velocity=[0.]*6)
    packet.header.stamp.sec = 10
    packet.header.stamp.nanosec = 1
    d.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_001))
    d.velocity_callback(packet)
    assert '恢复首帧' in d.mit_fault_reason
    assert d.agx_arm.move_mit.call_count == 6
    d.agx_arm.electronic_emergency_stop.assert_called_once()
