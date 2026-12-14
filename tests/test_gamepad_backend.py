"""Backend permit, selection and stop regressions without ROS init or hardware."""
from collections import deque
from concurrent.futures import Future
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import MethodType, SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import (GamepadCalibrationReturn, GamepadTeachReturn, PlanJointTarget, SelectGamepadControl,
                                      SelectGamepadTcp)
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from scripts.task.servo_tracking.core import FreshJoints, RobotModel, joint_speed_limits, load_config, pose_error
from scripts.task.servo_tracking.gamepad_backend import GamepadBackend, CartesianJogState
from scripts.task.servo_tracking.jog_increment import IncrementSettings
from scripts.tools.gamepad_control.core import (
    CARTESIAN_AXES, ControlSelection, ControlState, InputFrame, InputGate, VelocityIntentFilter,
)
from scripts.tools.gamepad_control.jog_trace import JogTrace
from scripts.tools.gamepad_control.settings import load_tool_config
from scripts.tools.gamepad_control.tcp_profiles import FLANGE_TCP, TcpProfile, builtin_tcp_profiles, save_tcp_profile
from tests.test_servo_tracking import CONFIG, URDF


class BackendState(NS):
    speed_scale = GamepadBackend.speed_scale


def backend(phase='ARMED'):
    now = time.monotonic()
    state = BackendState(phase=phase, reason='', prepare_rejection='', mode='sim', gp=load_tool_config(),
               selection=ControlSelection(), selection_observer=NS(confirmed=Mock(return_value=True), reset=Mock()),
               input=InputFrame('fixture', 1, 2, now, (0.,)*4, (0,)*4, False, False),
               input_seen=now, input_error='', input_gate=InputGate(),
               ui_seen=now, guard_seen=now, guard_state='idle',
               guard_status={'input_lb': True, 'input_generation': 1, 'gate_closed': True, 'stop_confirmed': True, 'stop_generation': 3,
                             'stop_requested_at': now, 'can_plan': True, 'epoch': 2},
               stop_started=0., stop_generation_required=3, rearm_after=0., config={'feedback_timeout': .25},
               control=ControlState(), epoch=4, session=1, after_stop='ARMED',
               intent_filter=VelocityIntentFilter(.04), requested_tcp_velocity=(.3,)*6,
               filtered_tcp_velocity=(.1,)*6, requested_joint_velocity=(.2,)*6,
               filtered_joint_velocity=(.1,)*6, bound_scale=.3, jog_pub=Mock(), queued_motion=None,
               servo_switched=True, heartbeat=Mock(), calibration_return=None,
               workframe=None, work_rotation=None, step_settings=IncrementSettings(), last_step=None,
               active_tcp=FLANGE_TCP, cartesian_jog=CartesianJogState(),
               trace=None, feedback=FreshJoints(), interpolated=FreshJoints(), forwarded=FreshJoints(),
               measurements=deque(maxlen=8), input_stamp=0.,
               bound_direction=0, last_jog=(0.,)*6)
    for name, method in GamepadBackend.__dict__.items():
        if callable(method) and not name.startswith('__'):
            setattr(state, name, MethodType(method, state))
    state._feedback_error = Mock(return_value='')
    state._request_guard = Mock(return_value=NS())
    state.get_logger = Mock(return_value=Mock())
    state.get_clock = Mock(return_value=NS(now=lambda: NS(to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time())))
    state.publish_status = Mock()
    state.control.start()
    # InputGate intentionally rejects the first frame to establish identity.
    try:
        state.input_gate.accept(state.input, now)
    except ValueError:
        pass
    state.input_gate.accept(state.input, now)
    return state


def message(sequence=3, *, axes=(0.,)*4, dpad=(0,)*4, lb=False, b=False, home=False, connected=True):
    msg = GamepadInput(guid='fixture', generation=1, sequence=sequence, connected=connected,
                       axes=list(axes), dpad=list(dpad), lb=lb, b=b, home=home, source='fixture')
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
    return msg


class GamepadCalibrationReturnTests(unittest.TestCase):
    def test_teach_return_pins_slider_speed_and_b_locks(self):
        for speed in (.05, .36, 1.):
            state = backend()
            state.model = RobotModel(URDF.read_text(), tip='link6')
            state.home_client = Mock()
            state.home_client.call_async.return_value = Future()
            request = GamepadTeachReturn.Request(request_id=42, joints=[.2, 1.4, -1.2, .3, 1., .1], speed_scale=speed)
            state.selection.control_mode = 'cartesian'
            self.assertFalse(state.set_teach_return(request, GamepadTeachReturn.Response()).success)
            state.selection.control_mode = 'single_axis'
            self.assertTrue(state.set_teach_return(request, GamepadTeachReturn.Response()).success)
            state.guard_status['calibration_return_lease_id'] = 42
            state.tick()
            plan = state.home_client.call_async.call_args.args[0]
            self.assertEqual((plan.purpose, plan.speed_scale, plan.target_revision), ('teach_return', speed, 42))
            state.on_input(message(b=True))
            self.assertEqual((state.after_stop, state.calibration_return.state), ('LOCKED', 'stopped'))

    def test_saved_goal_launches_from_the_click_with_neutral_gamepad(self):
        state = backend()
        state.model = RobotModel(URDF.read_text(), tip='link6')
        state.home_client = Mock()
        future = Future()
        state.home_client.call_async.return_value = future
        goal = [0.2, 1.4, -1.2, .3, 1., .1]
        request = GamepadCalibrationReturn.Request(request_id=77, joints=goal)
        self.assertTrue(state.set_calibration_return(request, GamepadCalibrationReturn.Response()).success)
        self.assertFalse(state._selection_ready())
        state.on_input(message(3))
        state.tick()
        self.assertEqual(state.phase, 'ARMED')
        state.home_client.call_async.assert_not_called()
        state.on_calibration_return_heartbeat(NS(data=77))
        state.guard_status['calibration_return_lease_id'] = 77
        state.tick()
        plan = state.home_client.call_async.call_args.args[0]
        self.assertEqual((plan.purpose, plan.target_revision, list(plan.joints)),
                         ('calibration_return', 77, goal))
        future.set_result(PlanJointTarget.Response(success=True, plan_id='return-plan'))
        self.assertEqual(state.phase, 'HOME_PLANNING')
        state.on_input(message(4, lb=True))
        self.assertEqual(state.calibration_return.state, 'stopped')
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))

    def test_active_session_cannot_stage_and_stale_window_withdraws_return(self):
        state = backend('ACTIVE')
        state.model = RobotModel(URDF.read_text(), tip='link6')
        request = GamepadCalibrationReturn.Request(request_id=78, joints=[.2, 1.4, -1.2, .3, 1., .1])
        self.assertFalse(state.set_calibration_return(request, GamepadCalibrationReturn.Response()).success)
        state.phase = 'ARMED'
        self.assertTrue(state.set_calibration_return(request, GamepadCalibrationReturn.Response()).success)
        state.calibration_return.received -= 1.
        state.tick()
        self.assertEqual(state.calibration_return.state, 'stopped')
        self.assertEqual(state.phase, 'STOPPING')
        state._request_guard.assert_called_with(False)


class GamepadBackendSelectionTests(unittest.TestCase):
    def test_open_before_gamepad_waits_for_first_input_before_arming(self):
        state = backend('WAITING')
        initial = state.input
        state.input = None
        self.assertFalse(state.start_session(None, NS()).success)
        self.assertEqual(state.phase, 'WAITING')
        state.input = initial
        self.assertTrue(state.start_session(None, NS()).success)
        self.assertEqual(state.phase, 'ARMED')

    def test_selection_barrier_uses_stopped_guard_fresh_input_and_released_buttons(self):
        state = backend()
        self.assertTrue(state._selection_ready())
        for field, value in (('phase', 'ACTIVE'), ('ui_seen', 0.), ('guard_seen', 0.)):
            old = getattr(state, field); setattr(state, field, value)
            self.assertFalse(state._selection_ready(), field)
            setattr(state, field, old)
        for key, value in (('gate_closed', False), ('other_action_active', True)):
            old = state.guard_status.get(key); state.guard_status[key] = value
            self.assertFalse(state._selection_ready(), key)
            state.guard_status[key] = old
        state.selection_observer.confirmed.return_value = False
        self.assertFalse(state._selection_ready())
        state.selection_observer.confirmed.return_value = True
        state.input = InputFrame('fixture', 1, 3, time.monotonic(), (0.,)*4, (0, 0, 0, 1), False, False)
        self.assertFalse(state._selection_ready())
        self.assertTrue(state._selection_ready(allow_navigation=True))

    def test_changed_selection_resets_motion_filter_and_neutral_history(self):
        state = backend()
        state.control.neutral_since = 1.; state.control.neutral_seen = True
        state.intent_filter.update((.3,)*6, 1.)
        state.intent_filter.update((.3,)*6, 1.04)
        epoch = state.epoch
        self.assertTrue(state._apply_selection('cartesian', 4)[0])
        self.assertEqual(state.selection.revision, 1)
        self.assertEqual(state.epoch, epoch+1)
        self.assertEqual(state.intent_filter.value, (0.,)*6)
        self.assertIsNone(state.control.neutral_since)
        self.assertFalse(state.control.neutral_seen)
        self.assertEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), (0.,)*6)
        state._request_guard.assert_not_called()
        for field in ('requested_tcp_velocity', 'filtered_tcp_velocity',
                      'requested_joint_velocity', 'filtered_joint_velocity'):
            self.assertEqual(getattr(state, field), (0.,)*6)

    def test_reference_frame_is_shared_and_requires_a_new_motion_permit(self):
        state = backend()
        request = SetBool.Request(data=True)
        self.assertFalse(state.select_reference_frame(request, SetBool.Response()).success)
        state.selection.select('cartesian', 1)
        revision = state.selection.revision
        self.assertTrue(state.select_reference_frame(request, SetBool.Response()).success)
        self.assertEqual(state.selection.revision, revision+1)
        self.assertIs(state.active_tcp, FLANGE_TCP)
        self.assertFalse(state.control.neutral_seen)
        self.assertEqual(state.phase, 'ARMED')
        state.selection.select('cartesian_axis', 2)
        self.assertEqual(state.selection.reference_frame, 'tool')
        state.phase = 'ACTIVE'
        self.assertFalse(state.select_reference_frame(SetBool.Request(data=False), SetBool.Response()).success)
        self.assertEqual(state.selection.reference_frame, 'tool')

    def test_queued_old_input_cannot_renew_an_active_lease(self):
        state = backend('ACTIVE')
        stale = message(lb=True)
        stale.header.stamp.sec -= 1
        state.on_input(stale)
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'LOCKED'))
        self.assertIn('源时间', state.stop_reason)
        self.assertFalse(state._fresh_input())

    def test_locked_or_active_selection_cannot_change_revision_or_unlock(self):
        for phase in ('ACTIVE', 'PREPARING', 'STOPPING', 'LOCKED', 'STOP_UNKNOWN'):
            state = backend(phase)
            self.assertFalse(state._apply_selection('cartesian', 5)[0])
            self.assertEqual(state.phase, phase)
            self.assertEqual(state.selection.revision, 0)
            state.jog_pub.publish.assert_not_called()

    def test_tcp_selection_updates_both_kinematics_and_feedback_reference_at_rest(self):

        state = backend()
        state.robot_description = URDF.read_text()
        state.builtin_tcps = builtin_tcp_profiles((0.,)*6)
        state.active_tcp = FLANGE_TCP
        state.model = state._tcp_model(FLANGE_TCP)
        q = np.array(load_config(CONFIG)['initial_joints'])
        flange_pose = state.model.transforms(q)[0]
        profile = TcpProfile('圆孔中心', (.035, -.015, .110), (4., -5., 6.))
        with TemporaryDirectory() as directory:
            state.tcp_profiles_file = Path(directory) / 'tcp_profiles.yaml'
            save_tcp_profile(profile, state.tcp_profiles_file)
            state.phase = 'ACTIVE'
            request = SelectGamepadTcp.Request(name=profile.name)
            self.assertFalse(state.select_tcp(request, SelectGamepadTcp.Response()).success)
            self.assertEqual(state.active_tcp, FLANGE_TCP)
            state.phase = 'ARMED'
            self.assertTrue(state.select_tcp(request, SelectGamepadTcp.Response()).success)

        self.assertEqual(state.active_tcp, profile)
        self.assertFalse(state.control.neutral_seen)
        expected = flange_pose[:3, 3] + flange_pose[:3, :3] @ profile.position_m
        actual = state.model.pose(q)
        np.testing.assert_allclose(actual[:3], expected, atol=1e-12)
        np.testing.assert_allclose(Rotation.from_quat(actual[3:]).as_matrix(),
                                   flange_pose[:3, :3] @ Rotation.from_euler('xyz', profile.rpy_deg,
                                                                          degrees=True).as_matrix())
        epsilon = 1e-7
        linear_jacobian = np.column_stack([
            (state.model.pose(q + step)[:3] - state.model.pose(q - step)[:3]) / (2 * epsilon)
            for step in np.eye(6) * epsilon
        ])
        np.testing.assert_allclose(state.model.jacobian(q)[:3], linear_jacobian, atol=1e-8)
        state._request_guard.assert_not_called()

    def test_accepted_tail_requires_fresh_time_and_current_running_permit(self):
        state = backend('ACTIVE')
        state.config = load_config(CONFIG)
        state.model = RobotModel(URDF.read_text(), tip='link6')
        tail = JointState(name=['joint'+str(index) for index in range(1, 7)],
                          position=state.config['initial_joints'], velocity=[.2]*6)
        tail.header.stamp.sec = int(time.time())
        with patch('time.time', return_value=tail.header.stamp.sec - .05):
            state.on_trajectory_tail(tail)
            self.assertIsNone(state.queued_motion)
            state.guard_state = 'running'
            state.on_trajectory_tail(tail)
            sample = state.queued_motion
            self.assertIsNotNone(sample)
            delay = state._queued_braking(sample[3])[2]
            self.assertAlmostEqual(delay, .03)
            tail.header.stamp.sec -= 2
            state.on_trajectory_tail(tail)
            self.assertIs(state.queued_motion, sample)
        state._begin_stop('ARMED', 'LB released')
        self.assertIsNone(state.queued_motion)

    def test_dpad_selection_is_press_edge_clamped_and_does_not_repeat(self):
        state = backend()
        for sequence in range(3, 12):
            state.on_input(message(sequence, dpad=(0, 0, 0, 1)))
        self.assertEqual(state.selection.joint_index, 2)
        self.assertEqual(state.selection.revision, 1)
        state.on_input(message(12))
        state.on_input(message(13, dpad=(0, 0, 0, 1)))
        self.assertEqual(state.selection.joint_index, 3)
        state.selection.select('single_axis', 6)
        revision = state.selection.revision
        state.on_input(message(14)); state.on_input(message(15, dpad=(0, 0, 0, 1)))
        self.assertEqual((state.selection.joint_index, state.selection.revision), (6, revision))

    def test_active_navigation_does_not_select_and_cartesian_dpad_is_not_navigation(self):
        for phase, mode in (('ACTIVE', 'single_axis'), ('ACTIVE', 'cartesian_axis'), ('ARMED', 'cartesian')):
            state = backend(phase); state.selection.select(mode, 1)
            state._begin_prepare = Mock()
            state.on_input(message(dpad=(0, 0, 0, 1), lb=phase == 'ACTIVE'))
            self.assertEqual(state.selection.axis_index, 1)

    def test_four_directions_follow_both_two_by_three_grids(self):
        # Each row lists the resulting axis for up, down, left and right.
        neighbors = ((1, 4, 1, 2), (2, 5, 1, 3), (3, 6, 2, 3),
                     (1, 4, 4, 5), (2, 5, 4, 6), (3, 6, 5, 6))
        for mode in ('single_axis', 'cartesian_axis'):
            for axis, targets in enumerate(neighbors, 1):
                for direction, target in enumerate(targets):
                    with self.subTest(mode=mode, axis=axis, direction=direction):
                        state = backend()
                        state.selection.select(mode, axis)
                        revision = state.selection.revision
                        dpad = [0] * 4
                        dpad[direction] = 1
                        for sequence in (3, 4, 5):
                            state.on_input(message(sequence, dpad=dpad))
                        self.assertEqual(state.selection.axis_index, target)
                        self.assertEqual(state.selection.revision, revision + (target != axis))
                    state._request_guard.assert_not_called()

    def test_diagonal_or_blocked_press_requires_a_new_press_after_release(self):
        for blocked in ('diagonal', 'unsettled', 'lb', 'stick', 'stale'):
            with self.subTest(blocked=blocked):
                state = backend('WAITING')
                down = (0, 1, 0, 0)
                if blocked == 'stale':
                    state.input_seen -= 1.
                state.selection_observer.confirmed.return_value = blocked != 'unsettled'
                state.on_input(message(3, dpad=(0, 1, 0, 1) if blocked == 'diagonal' else down,
                                       lb=blocked == 'lb', axes=(.5 if blocked == 'stick' else 0., 0., 0., 0.)))
                state.selection_observer.confirmed.return_value = True
                state.on_input(message(4, dpad=down))
                self.assertEqual(state.selection.joint_index, 1)
                state.on_input(message(5))
                state.on_input(message(6, dpad=down))
                self.assertEqual(state.selection.joint_index, 4)

    def test_speed_changes_update_shared_scale_while_released_and_idle(self):
        state = backend()
        state.on_speed(NS(data=.4))
        for mode in ('single_axis', 'cartesian', 'cartesian_axis'):
            state.selection.select(mode, 1)
            self.assertEqual(state.speed_scale, .4)
        state.phase = 'ACTIVE'; state.on_speed(NS(data=.6))
        self.assertEqual(state.selection.speed_scale, .4)
        state.phase = 'ARMED'
        state.input = InputFrame('fixture', 1, 3, time.monotonic(), (0.,)*4, (0,)*4, True, False)
        state.on_speed(NS(data=.6))
        self.assertEqual(state.selection.speed_scale, .4)


class GamepadCartesianAxisSimulationTests(unittest.TestCase):
    def test_recorded_wrist_singularity_can_lift_and_reverse_at_the_same_permit(self):
        # Real 20:28 session. Encoders and the admitted trajectory both stopped here.
        initial = np.deg2rad([.105, .196, -.317, -11.249, 0., 11.328])
        model = RobotModel(URDF.read_text(), tip='link6')
        for mode, up in (('cartesian_axis', (.10158, -1., 0., 0.)),
                         ('cartesian', (0., 0., 0., -1.)),
                         ('cartesian', (0., 0., -.27147, -1.))):
            with self.subTest(mode=mode, up=up), patch('time.monotonic', return_value=100.) as clock:
                state = backend('ACTIVE')
                state.mode, state.guard_state, state.model = 'real', 'running', model
                state.selection.select(mode, 3)
                state.config = state.velocity_config = load_config(CONFIG)
                state.config.update(joint_speed=state.gp['joint_speed'], joint_acceleration=state.gp['joint_acceleration'])
                q = initial.copy()
                state.feedback = NS(get=lambda timeout: q, stamp=0.)
                down = (0., 1., 0., 0.) if mode == 'cartesian_axis' else (0., 0., 0., 1.)

                def move(axes, ticks):
                    samples = []
                    for _ in range(ticks):
                        clock.return_value += .01
                        state.input_seen = state.guard_seen = state.ui_seen = clock.return_value
                        state.input = replace(state.input, received_at=clock.return_value, axes=axes, lb=True)
                        state._control_tick()
                        self.assertEqual(state.phase, 'ACTIVE', state.reason)
                        q[:] = model.check_joints(q + .01 * np.array(state.last_jog))
                        samples.append(model.pose(q))
                    return np.array(samples)

                origin = model.pose(q)
                descent = move(down, 8)
                if model.lower[1] < -.01 and model.upper[2] > .01:
                    self.assertLess(descent[-1, 2], origin[2])
                    self.assertLess(np.max(np.linalg.norm(descent[:, :2]-origin[:2], axis=1)), .0004)
                else:
                    np.testing.assert_array_equal(q, initial)
                    self.assertTrue(state.cartesian_jog.blocked)
                lifted = move(up, 135)
                self.assertGreater(lifted[-1, 2] - origin[2], .05)
                self.assertLess(np.max(np.linalg.norm(lifted[:, :2] - origin[:2], axis=1)), .0004)
                if not up[2]:
                    for pose in lifted:
                        self.assertLess(np.linalg.norm(pose_error(pose, origin)[1]), state.config['orientation_tolerance'])
                returned = move(down, 70)
                self.assertGreater(lifted[-1, 2] - returned[-1, 2], .015)
                self.assertFalse(state.cartesian_jog.blocked)

    def test_all_directions_drive_the_model_and_clear_jog_on_stick_center_and_lb_release(self):
        model = RobotModel(URDF.read_text(), tip='link6')
        config = load_config(CONFIG)
        gp = load_tool_config()
        config['joint_speed'] = min(config['joint_speed'], gp['joint_speed'])
        config['joint_acceleration'] = min(config['joint_acceleration'], gp['joint_acceleration'])
        dt = 1. / gp['control_rate_hz']
        zero = (0.,)*6
        weights = np.array([1., 1., 1., .25, .25, .25])
        for axis, name in enumerate(CARTESIAN_AXES):
            for sign in (1, -1):
                with self.subTest(axis=name, sign=sign), patch('time.monotonic', return_value=100.) as clock:
                    q = np.array(config['initial_joints'])
                    start = model.pose(q)
                    state = backend()
                    state.config = state.velocity_config = config
                    state.model = model
                    state.feedback = NS(get=lambda timeout: q, stamp=time.time())
                    state.guard_client = Mock()
                    selection = SelectGamepadControl.Request(control_mode='cartesian_axis', joint_index=axis+1)
                    self.assertTrue(state.select_control(selection, SelectGamepadControl.Response()).success)
                    self.assertEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), zero)
                    state.on_input(message(3, lb=True))
                    self.assertEqual(state.phase, 'ARMED')
                    state.guard_client.call_async.assert_not_called()
                    clock.return_value = 100.02
                    state.on_input(message(4))
                    clock.return_value = 100.18
                    state.on_input(message(5))
                    clock.return_value = 100.20
                    state.on_input(message(6, lb=True))
                    self.assertEqual(state.phase, 'PREPARING')
                    state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='running',
                                                           epoch=state.prepare_guard_epoch + 1, gate_closed=False))))
                    self.assertEqual(state.phase, 'ACTIVE')

                    axes = (.6, -.65*sign, .8, -.4)
                    dpad = (0, 0, 0, 1)
                    limits = joint_speed_limits(config, state.selection.speed_scale)
                    for step in range(1, 41):
                        clock.return_value = 100.20 + step*dt
                        state.ui_seen = state.guard_seen = clock.return_value
                        state.on_input(message(6+step, axes=axes, dpad=dpad, lb=True))
                        state.tick()
                        velocity = np.array(state.jog_pub.publish.call_args.args[0].velocities)
                        self.assertTrue(np.all(np.abs(velocity) <= limits + 1e-12))
                        q += dt * velocity
                    self.assertEqual(state.phase, 'ACTIVE')
                    self.assertEqual(state.selection.cartesian_axis_index, axis+1)
                    for intent in (state.requested_tcp_velocity, state.filtered_tcp_velocity):
                        self.assertGreater(sign * intent[axis], 0.)
                        self.assertEqual(sum(component != 0. for component in intent), 1)
                    linear, angular = pose_error(model.pose(q), start)
                    delta = weights * np.r_[linear, angular]
                    self.assertGreater(sign * delta[axis], 2e-5)
                    self.assertGreater(sign * delta[axis] / np.linalg.norm(delta), .95)

                    state.on_input(message(47, axes=(.6, 0., .8, -.4), dpad=dpad, lb=True))
                    state.tick()
                    self.assertEqual(state.phase, 'ACTIVE')
                    self.assertEqual(state.filtered_tcp_velocity, zero)
                    self.assertEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), zero)
                    clock.return_value += dt
                    state.on_input(message(48, axes=axes, lb=True))
                    state.tick()
                    clock.return_value += dt
                    state.on_input(message(49, axes=axes, lb=True))
                    state.tick()
                    self.assertNotEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), zero)
                    state.on_input(message(50, axes=axes, lb=False))
                    self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))
                    self.assertEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), zero)


class GamepadCartesianJogTests(unittest.TestCase):
    def model(self):
        return RobotModel(URDF.read_text(), tip='link6', tip_offset=(.001, -.003, .201, 0., 0., 0.))

    def test_free_tool_rotation_step_reaches_selected_angle_without_requesting_a_pivot(self):
        state = backend('ACTIVE')
        state.model = self.model()
        state.config = state.velocity_config = load_config(CONFIG)
        state.selection.select('cartesian_axis', 5)
        state.selection.reference_frame = 'tool'
        state.step_settings = IncrementSettings(enabled=True)
        q = np.array(state.config['initial_joints'])
        start = state.model.transforms(q)[0]
        state.input = replace(state.input, axes=(0., -1., 0., 0.), lb=True)
        for tick in range(300):
            now = 1. + .01 * tick
            state.feedback.stamp = now
            velocity = state._cartesian_velocity(q, now)
            q += .01 * velocity
            state.last_jog = velocity
            if state.cartesian_jog.increment.status == '步进完成':
                break
        self.assertEqual(state.cartesian_jog.increment.status, '步进完成')
        delta = Rotation.from_matrix(state.model.transforms(q)[0, :3, :3] @ start[:3, :3].T)
        self.assertAlmostEqual(np.rad2deg(delta.as_rotvec() @ start[:3, 1]), 1., delta=.05)

    def test_tangential_cartesian_jog_at_a_bound_discards_only_roundoff(self):
        state = backend('ACTIVE')
        state.selection.select('cartesian', 1)
        state.guard_state = 'running'
        state.model = self.model()
        state.config = state.velocity_config = load_config(CONFIG)
        q = np.array(state.config['initial_joints'])
        q[3] = state.model.lower[3] + .005
        state.feedback = NS(get=lambda timeout: q, stamp=time.time())
        state.input = InputFrame('fixture', 1, 3, time.monotonic(), (0., -.8, 0., 0.), (0,)*4, True, False)
        for delta, allowed in ((-1e-16, True), (-.001, False), (.003, True)):
            state._cartesian_velocity = Mock(return_value=np.array([.12, 0., 0., delta, 0., 0.]))
            state.tick()
            jog = np.array(state.jog_pub.publish.call_args.args[0].velocities)
            self.assertEqual(jog[0] > 0., allowed)
            self.assertEqual(jog[3], max(delta, 0.))

    def test_trace_keeps_raw_stages_and_each_side_of_the_event(self):
        q = np.array(load_config(CONFIG)['initial_joints'])
        warn = Mock()
        with TemporaryDirectory() as output:
            trace = JogTrace(output, 100., warn)
            for i in range(451):
                t = i/100.
                if i == 300:
                    trace.trigger(t, 'test', {'source_s': 123.})
                trace.sample(t, dict(monotonic_s=t, axes=[np.float32(.8)], tcp=FLANGE_TCP.as_dict(),
                                     measured={'source_s': t, 'q_rad': q.tolist()}, interpolated=None,
                                     forwarded=None, tail=None))
            trace.close()
            warn.assert_not_called()
            report = json.loads((Path(output)/'jog_event_0001.json').read_text())
            self.assertEqual(report['events'][0]['details']['source_s'], 123.)
            samples = report['samples']
            self.assertEqual((samples[0]['monotonic_s'], samples[-1]['monotonic_s']), (1., 4.))
            self.assertEqual(samples[0]['measured']['q_rad'], q.tolist())
            self.assertIsNone(samples[0]['forwarded'])

class GamepadBackendStopTests(unittest.TestCase):
    def test_release_dwell_counts_during_stop_and_an_early_lb_press_cannot_start_motion(self):
        for early_press in (False, True):
            with self.subTest(early_press=early_press), patch('time.monotonic', return_value=100.) as clock:
                state = backend('ACTIVE')
                state._begin_prepare = Mock()
                state.on_input(message(3))
                clock.return_value += .10
                state.on_input(message(4))
                clock.return_value += .08
                state.on_input(message(5))
                self.assertTrue(state.control.neutral_seen)
                if early_press:
                    state.on_input(message(6, lb=True))
                self.assertEqual(state.phase, 'STOPPING')
                state._begin_prepare.assert_not_called()
                state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='holding',
                    stop_generation=4, stop_requested_at=100., stop_confirmed=True))))
                self.assertEqual(state.phase, 'ARMED')
                clock.return_value += .01
                state.on_input(message(7, lb=True))
                self.assertEqual(state._begin_prepare.call_count, int(not early_press))
                if early_press:
                    state.on_input(message(8))
                    clock.return_value += .17
                    state.on_input(message(9))
                    state.on_input(message(10, lb=True))
                    state._begin_prepare.assert_called_once()

    def test_lb_sample_from_before_stop_confirmation_arriving_late_requires_release(self):
        state = backend('ARMED')
        state.control.neutral_seen = True
        state.rearm_after = time.monotonic() - .02
        state._begin_prepare = Mock()
        delayed = message(3, lb=True)
        delayed.header.stamp.sec, delayed.header.stamp.nanosec = divmod(time.time_ns()-50_000_000, 1_000_000_000)
        state.on_input(delayed)
        state.on_input(message(4, lb=True))
        self.assertFalse(state.control.neutral_seen)
        state._begin_prepare.assert_not_called()

    def test_guard_pause_recovers_only_after_the_matching_stop_and_a_new_press(self):
        state = backend('ACTIVE')
        now = time.monotonic()
        pause = dict(state.guard_status, state='paused', reason='已暂停', pause_cause='gamepad_lb_released',
                     epoch=3, stop_generation=4, stop_requested_at=now-.15, stop_confirmed=False)
        state.on_guard(NS(data=json.dumps(pause)))
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))
        state._request_guard.assert_not_called()
        state.on_guard(NS(data=json.dumps(dict(pause, stop_confirmed=True))))
        self.assertEqual(state.phase, 'ARMED')
        state.on_input(message(3, lb=True))
        self.assertEqual(state.phase, 'ARMED')

    def test_new_hard_fault_overrides_a_recoverable_stop(self):
        state = backend('ACTIVE')
        pause = dict(state.guard_status, state='paused', reason='已松开 LB', pause_cause='gamepad_lb_released',
                     stop_generation=4, stop_confirmed=False)
        state.on_guard(NS(data=json.dumps(pause)))
        state.on_guard(NS(data=json.dumps(dict(pause, state='fault', stop_generation=5, stop_confirmed=True,
                                               reason='实测关节越界'))))
        self.assertEqual((state.phase, state.reason), ('LOCKED', '实测关节越界'))

    def test_hard_fault_after_rearming_requires_explicit_recovery(self):
        state = backend('ARMED')
        state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='fault', epoch=3, reason='实测反馈中断'))))
        self.assertEqual(state.after_stop, 'LOCKED')
        self.assertNotEqual(state.phase, 'ARMED')

    def test_previous_paused_epoch_cannot_cancel_next_prepare_or_authorize_jog(self):
        state = backend('PREPARING')
        state.prepare_guard_epoch = 2
        status = dict(state.guard_status, state='paused', pause_cause='gamepad_lb_released')
        state.on_guard(NS(data=json.dumps(status)))
        state.on_guard(NS(data=json.dumps(dict(status, state='running'))))
        self.assertEqual(state.phase, 'PREPARING')
        state.on_guard(NS(data=json.dumps(dict(status, state='fault', epoch=3, reason='已停止'))))
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'LOCKED'))

    def test_stop_clears_both_mode_histories_and_publishes_zero_without_filter_tail(self):
        state = backend('ACTIVE')
        state.intent_filter.update((.3,)*6, 1.)
        state.intent_filter.update((.3,)*6, 1.04)
        state._begin_stop('ARMED', 'LB released')
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))
        self.assertEqual(tuple(state.jog_pub.publish.call_args.args[0].velocities), (0.,)*6)
        self.assertEqual(state.intent_filter.value, (0.,)*6)
        self.assertIsNone(state.intent_filter.last_time)
        self.assertEqual(state.stop_generation_required, 4)
        state._request_guard.assert_called_once_with(False)

    def test_lb_b_disconnect_each_revoke_without_waiting_for_the_filter(self):
        for msg, destination in ((message(), 'ARMED'), (message(b=True, lb=True), 'LOCKED'),
                                 (message(connected=False), 'LOCKED')):
            state = backend('ACTIVE'); state._begin_stop = Mock()
            state.on_input(msg)
            self.assertEqual(state._begin_stop.call_args.args[0], destination)

    def test_armed_bad_feedback_transitions_the_backend_to_stopping_locked(self):
        state = backend(); state._feedback_error.return_value = 'joint3 越界'
        state.on_input(message())
        self.assertEqual(state.phase, 'STOPPING')
        self.assertEqual(state.after_stop, 'LOCKED')

    def test_recovery_cannot_use_stale_guard_or_a_previous_stop_generation(self):
        for stale, generation in ((True, 3), (False, 2)):
            state = backend('LOCKED')
            if stale: state.guard_seen = time.monotonic()-.36
            state.guard_status['stop_generation'] = generation
            response = state.recover_session(None, NS(success=None, message=''))
            self.assertFalse(response.success)
            self.assertEqual(state.phase, 'LOCKED')

    def test_guard_rejection_survives_following_lb_frames(self):
        state = backend('PREPARING')
        state._prepared(NS(result=lambda: NS(success=False, message='机械臂模式未就绪')), state.epoch)
        for seq, held in [(3, True), (4, True), (5, False)]:
            state.on_input(message(seq, lb=held))
            self.assertEqual(state.phase, 'ARMED')
            self.assertEqual(state.prepare_rejection, '机械臂模式未就绪')

    def test_running_before_successful_same_epoch_permit_ack_stays_active(self):
        state = backend('ACTIVE')
        state._prepared(NS(result=lambda: NS(success=True)), state.epoch)
        self.assertEqual(state.phase, 'ACTIVE')
        state._request_guard.assert_not_called()

    def test_running_before_failed_same_epoch_permit_ack_locks(self):
        state = backend('ACTIVE'); state._begin_stop = Mock()
        state._prepared(NS(result=lambda: NS(success=False, message='rejected')), state.epoch)
        self.assertEqual(state._begin_stop.call_args.args[0], 'LOCKED')

    def test_old_epoch_successful_permit_ack_is_revoked(self):
        state = backend('ACTIVE')
        state._prepared(NS(result=lambda: NS(success=True)), state.epoch-1)
        state._request_guard.assert_called_once_with(False)


if __name__ == '__main__':
    unittest.main()
