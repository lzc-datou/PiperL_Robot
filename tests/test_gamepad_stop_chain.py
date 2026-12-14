"""Stop and feedback regressions. All drive services and device readings are simulated."""
from concurrent.futures import Future
from dataclasses import replace
import os
from threading import Lock
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

try:
    import numpy as np
    from scipy.spatial.transform import Rotation
    from scripts.task.servo_tracking.core import RobotModel, load_config, JOINTS, FreshJoints
    from tests.test_servo_tracking import CONFIG, URDF
    from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
    from pyAgxArm.protocols.can_protocol.drivers.piper_l.default.driver import Driver
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from scripts.tools.gamepad_control import input_adapter as ev
    from scripts.tools.gamepad_control.ros_bridge import GamepadBridge
    from scripts.tools.gamepad_control.app import GamepadWindow
    from tests import test_servo_guard_recovery as guard_tests
    from tests.test_gamepad_backend import backend, message
    ROS = True
except ImportError:
    ROS = False


@unittest.skipUnless(ROS, 'Requires the project ROS environment')
class GamepadStopChainTests(unittest.TestCase):
    def test_manual_enable_after_startup_uses_fresh_status_for_control_gate(self):
        from builtin_interfaces.msg import Time
        status = NS(driver_enable_status=True, voltage_too_low=False, motor_overheating=False,
                    driver_overcurrent=False, driver_overheating=False, collision_status=False,
                    driver_error_status=False, stall_status=False)
        feedback = NS(timestamp=time.time(), msg=NS(foc_status=status, vol=24, foc_temp=20,
                      motor_temp=20, bus_current=0, foc_status_code=0))
        driver = NS(enable_flag=False, auto_enable=False, control_ready=True, can_port='can0',
                    arm_joint_names=JOINTS, _STATUS_TIMEOUT_S=2., agx_arm=Mock(),
                    get_clock=lambda: NS(now=lambda: NS(to_msg=Time)), motor_status_pub=Mock(),
                    get_logger=Mock(), _check_arm_ready=lambda: True,
                    _publish_arm_status=Mock(), _publish_effector_status=Mock())
        driver.agx_arm.is_ok.return_value = True
        driver.agx_arm.get_driver_states.return_value = feedback
        def gate(opened):
            return AgxArmRosNode._control_gate_callback(driver, NS(data=opened), NS()).success
        AgxArmRosNode._publish_status(driver)
        self.assertTrue(driver.enable_flag)
        self.assertTrue(gate(True))
        driver.agx_arm.get_driver_states.side_effect = lambda axis: None if axis == 3 else feedback
        AgxArmRosNode._publish_status(driver)
        self.assertFalse(driver.enable_flag)
        self.assertFalse(gate(True))
        self.assertFalse(driver.control_enabled)
        self.assertTrue(gate(False))

    def test_press_release_survives_subsequent_held_snapshot_until_consumed(self):
        pad = ev.EvdevInput()
        device = dict(bus=ev.BUS_USB, buttons=pad.key_codes, guid='pad', input_report=None)
        reader, writer = os.pipe2(os.O_NONBLOCK)
        try:
            for code, value in ((ev.BTN_EAST, 1), (ev.BTN_EAST, 0), (ev.BTN_TL, 0), (ev.BTN_TL, 1)):
                os.write(writer, ev.INPUT_EVENT.pack(0, 0, ev.EV_KEY, code, value))
                os.write(writer, ev.INPUT_EVENT.pack(0, 0, 0, 0, 0))
            samples = []
            def keys(fd, codes):
                samples.append(True)
                pad.running = len(samples) < 2
                return {key: key == ev.BTN_TL for key in codes}
            pad.running = True
            with patch.object(ev, '_pressed', keys), patch.object(ev, '_absinfo', return_value=(0,-100,100,0,0,0)):
                pad._stream_device(reader, device, None, None)
            frame = pad.latest()
            self.assertTrue(frame['b'])
            self.assertFalse(frame['lb'])
            self.assertEqual((frame['b_press_sequence'], frame['lb_release_sequence']), (1, 1))
            newer = pad.latest()
            self.assertEqual((newer['b_press_sequence'], newer['lb_release_sequence']), (1, 1))
        finally:
            os.close(reader)
            os.close(writer)

    def test_waiting_session_discards_neutral_on_both_timeout_paths(self):
        for timer in (True, False):
            with self.subTest(timer=timer), patch('time.monotonic', return_value=100.) as clock:
                state = backend()
                state.on_input(message(3))
                clock.return_value += .16
                state.on_input(message(4))
                self.assertTrue(state.control.neutral_seen)
                clock.return_value += .6
                if timer:
                    state.tick()
                state.on_input(message(5, lb=True, axes=(0.,-.8,0.,0.)))
                self.assertFalse(state.control.neutral_seen)
                self.assertEqual(state.phase, 'ARMED')

    def test_manual_mode_reconnect_only_reads_motor_state(self):
        driver = NS(pub_rate=200, auto_enable=False, enable_flag=True, enable_timeout=1.,
                    control_ready=True, _control_ready_logged=True, cpv_cv_configured_joints=set(),
                    agx_arm=Mock(), _enable_arm=Mock(), get_logger=Mock(),
                    _publish_joint_states=Mock(), _publish_pose=Mock(), _publish_leader_joint_states=Mock())
        driver.agx_arm.is_ok.side_effect = [False, True]
        driver.agx_arm.get_joint_enable_status.return_value = False
        with patch('agx_arm_ctrl.agx_arm_ctrl_single_node.rclpy.ok', side_effect=[True, True, False]):
            AgxArmRosNode._publish_thread(driver)
        driver._enable_arm.assert_not_called()
        self.assertFalse(driver.enable_flag)

    def test_sdk_requires_three_fresh_groups_and_uses_oldest_time(self):
        now = time.time()
        parser = NS(feedback_lock=Lock())
        sdk = NS(_parser=parser, _JOINT_NUMS=6, _ctx=NS(fps=NS(get_fps=lambda k: 100.)))
        for i, key in enumerate(('joint_12','joint_34','joint_56')):
            self.assertIsNone(Driver.get_joint_angles(sdk))
            fields = {f'joint_{2*i+1}': .1, f'joint_{2*i+2}': .2}
            setattr(parser, key, NS(timestamp=now-.01*i, msg=NS(**fields), msg_type=key))
        self.assertEqual(Driver.get_joint_angles(sdk).timestamp, now-.02)
        parser.joint_12.timestamp -= .08
        self.assertIsNone(Driver.get_joint_angles(sdk))
        for group in (parser.joint_12, parser.joint_34, parser.joint_56):
            group.timestamp = now - 1.
        self.assertIsNone(Driver.get_joint_angles(sdk))

    def test_guard_revokes_on_input_callback_and_ignores_delayed_interpolation(self):
        for pressed, lb, expected in ((True, True, 'fault'), (False, False, 'paused')):
            guard = guard_tests.ServoGuardRecoveryTests().guard()
            guard.gamepad_mode, guard.state = True, 'running'
            guard.gamepad_identity, guard.gamepad_sequence = None, -1
            guard.require_verified_gamepad_link = guard.require_verified_gamepad_mapping = True
            frame = message(3, b=pressed, lb=lb)
            frame.source, frame.link_verified, frame.mapping_verified = 'evdev', True, True
            guard.on_gamepad_input(frame)
            self.assertEqual(guard.state, expected)
            guard.on_commanded(JointState())
            guard.driver_output.publish.assert_not_called()

    def test_repeated_stop_preserves_pending_and_failed_hold(self):
        guard = guard_tests.ServoGuardRecoveryTests().guard()
        guard.state = 'running'
        guard.stop('B', fault=True)
        guard.enable(NS(data=False), NS())
        guard.gate.complete()
        guard.stop_observer.confirmed = Mock(return_value=True)
        guard.tick()
        self.assertTrue(guard.stop_hold_required)
        self.assertFalse(guard.stop_confirmed)
        guard.hold.complete(success=False)
        guard.tick()
        self.assertFalse(guard.stop_confirmed)
        self.assertTrue(guard.hold_pending)
        guard.stop('重试保持')
        self.assertEqual(len(guard.hold.calls), 2)
        guard.hold.complete()
        guard.gate.complete()
        guard.tick()
        self.assertTrue(guard.stop_confirmed)

    def test_position_hold_closes_gate_before_read_and_blocks_late_setpoint(self):
        for fast in (True, False):
            driver = NS(control_ready=True, control_enabled=True, enable_flag=True,
                        _control_gate_block_logged=False, _check_arm_ready=lambda: True, agx_arm=Mock(),
                        is_switch_seamlessly=True, is_mit_mode=fast, get_logger=Mock())
            driver._check_can_control = lambda: AgxArmRosNode._check_can_control(driver)
            q = [.12] * 6
            def read():
                self.assertFalse(driver.control_enabled)
                return NS(timestamp=time.time(), hz=200., msg=q)
            driver.agx_arm.get_joint_angles.side_effect = read
            self.assertTrue(AgxArmRosNode._hold_position_callback(driver, None, Trigger.Response()).success)
            AgxArmRosNode._joint_states_callback(driver, JointState())
            expected = driver.agx_arm.move_js if fast else driver.agx_arm.move_j
            expected.assert_called_once_with(q)
            self.assertEqual(len(driver.agx_arm.method_calls), 2)

    def test_driver_reports_hold_write_failure(self):
        driver = NS(_check_arm_ready=lambda:True, enable_flag=True, agx_arm=Mock(),
                    is_switch_seamlessly=False, get_logger=Mock())
        driver.agx_arm.get_joint_angles.return_value = NS(timestamp=time.time(), hz=200., msg=[0.]*6)
        driver.agx_arm.move_js.side_effect = OSError('test write failure')
        response = AgxArmRosNode._hold_position_callback(driver, Trigger.Request(), Trigger.Response())
        self.assertFalse(response.success)
        self.assertIn('test write failure',response.message)

    def test_fallback_waits_for_both_independent_services(self):
        bridge = NS(real_gate=Mock(), real_hold=Mock())
        pending = {}
        for client in (bridge.real_gate, bridge.real_hold):
            client.call_async.return_value = Future()
        bridge.real_hold.service_is_ready.return_value = False
        self.assertFalse(GamepadBridge.real_stop_fallback(bridge,pending))
        bridge.real_gate.call_async.return_value.set_result(NS(success=True))
        bridge.real_hold.service_is_ready.return_value = True
        self.assertFalse(GamepadBridge.real_stop_fallback(bridge,pending))
        bridge.real_hold.call_async.return_value.set_result(NS(success=True))
        self.assertTrue(GamepadBridge.real_stop_fallback(bridge,pending))
        bridge.real_gate.call_async.assert_called_once()
        bridge.real_hold.call_async.assert_called_once()

    def test_workpoint_rejects_delayed_source_on_fresh_status(self):
        bridge = NS(status_received=time.monotonic(), guard_received=time.monotonic(),
                    status=dict(state='ARMED',selection_ready=True,active_tcp={'name':'test'},
                    feedback=dict(age_s=.01, source_stamp=time.time()-1,xyz_m=[0.,0.,0.])))
        window = NS(bridge=bridge, close_requested_at=None, selection_request_pending=False,
                    _fresh_feedback=GamepadWindow._fresh_feedback, _input_released=lambda neutral: True)
        with self.assertRaises(ValueError):
            GamepadWindow._capture_workpoint(window)

    def test_j2_zero_edge_hold_is_legal_through_driver_forwarding(self):
        state = guard_tests.ServoGuardRecoveryTests().guard()
        state.gamepad_mode, state.state = True, 'running'
        state.gamepad_received = time.monotonic()
        state.model = RobotModel(URDF.read_text(), tip='link6')
        state.config = load_config(CONFIG)
        q = state.health.return_value.copy()
        q[1] = np.deg2rad(-.05)
        state.model.check_feedback(q, state.config['zero_feedback_tolerance'])
        state.health.return_value = q
        state.controller_hold(q)
        hold = state.output.publish.call_args.args[0].points[0]
        self.assertEqual(hold.positions[1], max(state.model.lower[1], q[1]))
        self.assertLess(q[1], 0.)
        state.commanded = FreshJoints()
        frame = JointState(name=JOINTS, position=list(hold.positions))
        frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        state.get_clock.return_value.now.return_value.to_msg.return_value = frame.header.stamp
        state.on_commanded(frame)
        state.driver_output.publish.assert_called_once()
        self.assertEqual(state.state, 'running')

    def test_mixed_motion_cannot_admit_wrong_rotation_axis(self):
        state = backend('ACTIVE')
        state.selection.select('cartesian', 1)
        state.model = RobotModel(URDF.read_text(), tip='link6')
        state.config = state.velocity_config = load_config(CONFIG)
        state.input = replace(state.input, axes=(0., -.6, -.78, 0.), lb=True)
        q = np.deg2rad([0., 50., -70., 0., 0., 0.])
        for tick in range(41):
            initial = state.model.transforms(q)[0, :3, :3]
            velocity = state._cartesian_velocity(q, 100. + tick * .01)
            q += .01 * velocity
            state.last_jog = velocity
            delta = Rotation.from_matrix(state.model.transforms(q)[0, :3, :3] @ initial.T).as_rotvec()
            self.assertLessEqual(np.linalg.norm(delta[:2]), .03 * max(0., delta[2]) + 1e-10)
        self.assertTrue(state.cartesian_jog.blocked)

    def test_j6_recorded_lower_boundary_releases_inward_immediately(self):
        state = backend('ACTIVE')
        state.model = RobotModel(URDF.read_text(), tip='link6')
        state.config = load_config(CONFIG)
        state.latched_bound = -6
        q = np.deg2rad([0., 50., -70., 0., 0., -169.076])
        outward = np.array([0., 0., 0., 0., 0., -.1])
        stopped, scale, joint = state._limit_jog(q, outward, time.monotonic())
        if q[5] > state.model.lower[5] + .1:
            self.assertLess(stopped[5], 0.)  # historical boundary is now interior
            q[5] = state.model.lower[5]
            stopped, scale, joint = state._limit_jog(q, outward, time.monotonic())
        self.assertEqual((stopped, scale, joint), ((0.,)*6, 0., -6))
        retreat, scale, _ = state._limit_jog(q, -outward, time.monotonic())
        self.assertGreater(retreat[5], 0.)
        tangent = np.array([.1, 0., 0., 0., 0., -1.e-17])
        moving, _, _ = state._limit_jog(q, tangent, time.monotonic(), coordinated=True)
        self.assertGreater(moving[0], 0.)

    def test_recorded_yaw_cross_talk_suppresses_unintended_translation(self):
        for rx, ry in ((.716823, -.128923), (1., -.16994), (-1., .138659), (1., -.175799)):
            state = backend('ACTIVE')
            state.selection.select('cartesian', 1)
            state.model = RobotModel(URDF.read_text(), tip='link6')
            state.config = state.velocity_config = load_config(CONFIG)
            state.input = replace(state.input, axes=(0., 0., rx, ry), lb=True)
            q = np.deg2rad([8.53, 28.59, -52.65, -10.91, 38.01, 34.4])
            state._cartesian_velocity(q, 100.)
            self.assertFalse(state.cartesian_jog.translating)
            self.assertTrue(state.cartesian_jog.turning)

    def test_both_consumers_catch_stop_edges_after_skipped_dds_frames(self):
        for kind, expected in (('b_press_sequence', 'fault'), ('lb_release_sequence', 'paused')):
            with self.subTest(kind=kind):
                msg = message(8, lb=True, b=False)
                setattr(msg, kind, 6)
                msg.source, msg.link_verified, msg.mapping_verified = 'evdev', True, True
                guard = guard_tests.ServoGuardRecoveryTests().guard()
                guard.gamepad_mode, guard.state = True, 'running'
                guard.gamepad_identity, guard.gamepad_sequence = ('fixture', 1), 4
                guard.require_verified_gamepad_link = guard.require_verified_gamepad_mapping = True
                guard.on_gamepad_input(msg)
                self.assertEqual(guard.state, expected)
                state = backend('ACTIVE')
                state._begin_stop = Mock()
                state.on_input(msg)
                self.assertEqual(state._begin_stop.call_args.args[0], 'LOCKED' if kind == 'b_press_sequence' else 'ARMED')
