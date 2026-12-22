"""Offline only: fake Guard, fake ROS services and local IPC with a fake CAN sink."""
from concurrent.futures import Future
from dataclasses import replace
import fcntl
import json
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from scripts.tools.control_panel.backend import Backend
from scripts.tools.control_panel.core import COMMANDS
from scripts.tools.gamepad_control.panel_link import advertise, PanelLink
from scripts.task.servo_tracking.guard import Guard, JOINTS
from tests.test_gamepad_backend import backend, message


def drive_state(ctrl='2', teach='2', enabled=True, lb=True):
    state = backend()
    state.mode, state.input_source = 'real', 'evdev'
    state.input = replace(state.input, lb=lb, link_verified=True, mapping_verified=True)
    state.guard_status.update(input_lb=lb, input_home=False, handover_input=True, drive=dict(ctrl_mode=ctrl, teach_status=teach,
        mode_feedback='1', arm_status='0', err_status='0', enabled=enabled, exclusive=True,
        arm_stamp=time.time(), motor_stamp=time.time()))
    state.config['fast_mode'] = False
    state.feedback.stamp = time.time()
    state._checked_feedback = Mock(return_value=(.1,)*6)
    state.takeover = state.panel = None
    state.guard_client, state.hold_client, state.home_client = Mock(), Mock(), Mock()
    for client in (state.guard_client, state.hold_client, state.home_client):
        client.call_async.return_value = Future()
    state.panel_heartbeat = Mock()
    return state


def confirmed(state):
    state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='idle',
        stop_generation=state.stop_generation_required, stop_requested_at=state.stop_started,
        stop_confirmed=True, pending_joint_actions=0))))


class CoordinationTests(unittest.TestCase):
    def test_startup_passive_and_b_requires_new_neutral_and_new_lb(self):
        state = backend('WAITING')
        state.auto_wait = True
        state.guard_client = Mock()
        state.tick()
        self.assertEqual(state.phase, 'ARMED')
        state.guard_client.call_async.assert_not_called()
        state.phase = 'ACTIVE'
        state.queued_motion = object()
        state.on_input(message(3, lb=True, b=True))
        self.assertIsNone(state.queued_motion)
        self.assertEqual(state.filtered_joint_velocity, (0.,)*6)
        state.on_input(message(4, lb=True, b=True))
        state._request_guard.assert_called_once_with(False)
        confirmed(state)
        self.assertEqual(state.phase, 'ARMED')
        state.on_input(message(5, lb=True))
        state.guard_client.call_async.assert_not_called()
        state.on_input(message(6))
        state.control.neutral_since -= .16
        state.on_input(message(7))
        state.on_input(message(8, lb=True))
        state.guard_client.call_async.assert_called_once()

    def test_b_cannot_clear_fault_or_stop_unknown(self):
        for phase in ('LOCKED', 'STOP_UNKNOWN', 'STOPPING'):
            state = backend(phase)
            state.after_stop = 'LOCKED'
            state.on_input(message(b=True))
            self.assertEqual((state.phase, state.after_stop), (phase,'LOCKED'))

    def test_autostandby_does_not_arm_held_lb_or_move_unverified_input(self):
        state = drive_state()
        state.phase, state.auto_wait = 'WAITING', True
        state.tick()
        self.assertEqual(state.phase, 'WAITING')
        state.input = replace(state.input, lb=False, link_verified=False)
        state.tick()
        self.assertEqual(state.phase, 'WAITING')
        state.hold_client.call_async.assert_not_called()
        state.guard_client.call_async.assert_not_called()
        state.home_client.call_async.assert_not_called()

    def test_guard_observes_b_first(self):
        state = backend('ACTIVE')
        state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='paused',
            epoch=3, stop_generation=4, pause_cause='gamepad_b', stop_confirmed=False))))
        state.on_input(message(b=True))
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))
        confirmed(state)
        self.assertEqual(state.phase, 'ARMED')

    def test_takeover_needs_explicit_request_and_new_can_feedback(self):
        state = drive_state(lb=False)
        state.tick()
        state.hold_client.call_async.assert_not_called()
        state.input = replace(state.input, lb=True)
        state.guard_status['input_lb'] = True
        state._begin_prepare()
        self.assertEqual(state.phase, 'TAKEOVER')
        state.hold_client.call_async.assert_called_once()
        state.hold_client.call_async.return_value.set_result(NS(success=True))
        state.tick()
        state.guard_status['drive']['ctrl_mode'] = '1'
        state.tick()
        state.guard_client.call_async.assert_not_called()
        state.guard_status['drive'].update(arm_stamp=time.time(), motor_stamp=time.time())
        state.feedback.stamp = time.time()
        state.tick()
        self.assertEqual(state.phase, 'PREPARING')
        state.guard_client.call_async.assert_called_once()

    def test_reject_active_teach_faults_stale_disabled_motion_and_duplicate_publisher(self):
        for changes in (dict(teach_status='1'), dict(teach_status='3'), dict(mode_feedback='6'),
                        dict(err_status='1'), dict(arm_status='1'), dict(enabled=False),
                        dict(arm_stamp=time.time()-2), dict(exclusive=False)):
            with self.subTest(changes=changes):
                state = drive_state()
                state.guard_status['drive'].update(changes)
                state._begin_prepare()
                state.hold_client.call_async.assert_not_called()
                state.guard_client.call_async.assert_not_called()
        state = drive_state()
        state.guard_status['handover_input'] = False
        state._begin_prepare()
        state.hold_client.call_async.assert_not_called()
        state = drive_state()
        state.selection_observer.confirmed.return_value = False
        state._begin_prepare()
        state.hold_client.call_async.assert_not_called()

    def test_negative_hold_reply_does_not_grant_jog_or_try_again(self):
        state = drive_state()
        state._begin_prepare()
        state.hold_client.call_async.return_value.set_result(NS(success=False, message='driver refused'))
        state.tick()
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'LOCKED'))
        self.assertIn('driver refused', state.stop_reason)
        state.tick()
        state.hold_client.call_async.assert_called_once()
        state.guard_client.call_async.assert_not_called()

    def test_home_gesture_must_stay_held_through_handover(self):
        state = drive_state()
        state.input = replace(state.input, home=True)
        state.guard_status['input_home'] = True
        state.phase = 'HOME_ARMING'
        state._begin_home_plan(time.monotonic())
        self.assertEqual(state.phase, 'TAKEOVER')
        msg = message(lb=True, home=False)
        msg.source, msg.link_verified, msg.mapping_verified = 'evdev', True, True
        state.on_input(msg)
        state.hold_client.call_async.return_value.set_result(NS(success=True))
        state.tick()
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'ARMED'))
        state.home_client.call_async.assert_not_called()

    def test_takeover_canceled_late_ack_never_restarts(self):
        for cancellation in ('lb', 'B', 'timeout', 'drift', 'fault', 'epoch'):
            with self.subTest(cancellation=cancellation):
                state = drive_state()
                state._begin_prepare()
                if cancellation in ('lb','B'):
                    msg = message(lb=cancellation=='B', b=cancellation=='B')
                    msg.source, msg.link_verified, msg.mapping_verified = 'evdev', True, True
                    state.on_input(msg)
                elif cancellation == 'drift':
                    state._checked_feedback.return_value = (.12,)*6
                elif cancellation == 'timeout':
                    state.takeover.started -= 3.
                elif cancellation == 'fault':
                    state.guard_status['drive']['enabled'] = False
                else:
                    state.guard_status['epoch'] += 1
                state.tick()
                self.assertEqual(state.phase, 'STOPPING')
                state.hold_client.call_async.return_value.set_result(NS(success=True))
                state.tick()
                state.guard_client.call_async.assert_not_called()
                state.home_client.call_async.assert_not_called()

    def test_guard_diagnostics_require_six_fresh_matching_motors(self):
        now = time.time_ns()
        header = NS(stamp=NS(sec=now//10**9, nanosec=now%10**9))
        def status(name, **values):
            return NS(name=name, hardware_id='test:'+name, level=0, OK=0,
                      values=[NS(key=k,value=v) for k,v in values.items()])
        motors = [status(j, enabled='true') for j in JOINTS]
        arm = [status('arm', ctrl_mode='2', teach_status='2', err_status='0',
                      arm_status='0', mode_feedback='1')]
        guard = NS(config={'can_port':'test'}, count_publishers=lambda _:1,
                   diagnostics={key:(time.monotonic(),NS(header=header,status=value))
                                for key,value in [('motor',motors),('arm',arm)]})
        self.assertTrue(Guard._gamepad_drive(guard)['enabled'])
        motors[-1].hardware_id = 'other:6'
        self.assertFalse(Guard._gamepad_drive(guard))
        motors.pop()
        self.assertFalse(Guard._gamepad_drive(guard))


class PanelIntegrationTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = Path(directory.name)
        paths = patch('scripts.tools.control_panel.backend.Path', return_value=root)
        paths.start()
        self.addCleanup(paths.stop)
        port = 'fakepanel'
        lease = (root/f'piper_can_{os.getuid()}_{port}.lock').open('a')
        self.lease = lease
        self.addCleanup(lease.close)
        fcntl.flock(lease, fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.state = drive_state('1', lb=False)
        self.state.panel = PanelLink(advertise(lease))
        self.addCleanup(self.state.panel.close)
        self.panel = Backend(port, discover=False, home_speed=50)
        self.addCleanup(self.panel.close)
        self.panel.connected, self.panel.transport = True, Mock()
        self.panel.snapshot()

    def until(self, predicate):
        deadline = time.monotonic()+1.
        while not predicate():
            self.assertLess(time.monotonic(), deadline, list(self.panel.events.queue))
            s = self.state
            s.input_seen = s.guard_seen = s.ui_seen = time.monotonic()
            s.input = replace(s.input, received_at=s.input_seen)
            s.guard_status['drive'].update(arm_stamp=time.time(),motor_stamp=time.time())
            self.panel.snapshot()
            s.tick()
            time.sleep(.003)

    def test_enable_one_frame_only_after_grant_and_wait_for_feedback(self):
        state = self.state
        state.guard_status['drive']['enabled'] = False
        self.panel.submit('enable')
        self.until(lambda: state.panel.action == 'enable' and state.panel.sent_at)
        self.assertTrue(self.panel.busy)
        self.panel.transport.send_frame.assert_called_once_with(*COMMANDS['enable'])
        state.guard_status['drive']['enabled'] = True
        self.until(lambda: not self.panel.busy)
        self.assertIn('已确认', self.panel.events.queue[-1])
        self.assertEqual(state.phase,'ARMED')
        state.guard_client.call_async.assert_not_called()

    def test_missing_enable_confirmation_does_not_retry_or_start_motion(self):
        state = self.state
        state.guard_status['drive']['enabled'] = False
        self.panel.submit('enable')
        self.until(lambda: state.panel.action == 'enable' and state.panel.sent_at)
        state.panel.started -= 3.
        self.until(lambda: not self.panel.busy)
        self.assertIn('未确认', self.panel.events.queue[-1])
        self.assertEqual((state.phase, state.after_stop), ('STOPPING', 'LOCKED'))
        self.panel.transport.send_frame.assert_called_once_with(*COMMANDS['enable'])
        state.guard_client.call_async.assert_not_called()
        state.home_client.call_async.assert_not_called()

    def test_home_via_guard_only_and_cancel_on_panel_loss(self):
        state = self.state
        self.panel.submit('home')
        self.until(lambda: state.calibration_return is not None)
        self.assertEqual(state.calibration_return.speed_scale, .1)
        state.guard_status['calibration_return_lease_id'] = state.calibration_return.request_id
        self.until(lambda: state.home_client.call_async.called)
        request = state.home_client.call_async.call_args.args[0]
        self.assertEqual(request.purpose, 'panel_home')
        self.assertEqual(list(request.joints), [0.]*6)
        transport = self.panel.transport
        self.panel.close()
        self.until(lambda: state.phase == 'STOPPING')
        self.assertEqual(state.calibration_return.state, 'stopped')
        transport.send_frame.assert_not_called()

    def test_busy_teach_return_and_held_lb_refuse_enable_home_and_reset(self):
        state = self.state
        for action in ('home','enable','reset'):
            for held in (True, False):
                state.input = replace(state.input, lb=held)
                state.guard_status['input_lb'] = held
                state.calibration_return = None if held else NS(state='moving', purpose='teach_return',
                    received=time.monotonic(), resume_phase='ARMED')
                self.panel.submit(action)
                self.until(lambda: not self.panel.busy)
                self.panel.transport.send_frame.assert_not_called()
                state.home_client.call_async.assert_not_called()

    def test_home_after_drag_requires_new_mode_then_confirmed_stop(self):
        state = self.state
        self.panel.home_speed = 5
        state.guard_status['drive']['ctrl_mode'] = '2'
        self.panel.submit('home')
        self.until(lambda: state.calibration_return is not None)
        owner = state.calibration_return.request_id
        state.guard_status['calibration_return_lease_id'] = owner
        self.until(lambda: state.phase == 'TAKEOVER')
        state.hold_client.call_async.return_value.set_result(NS(success=True))
        state.tick()
        state.home_client.call_async.assert_not_called()
        state.feedback.stamp = time.time()
        state.guard_status['drive']['ctrl_mode'] = '1'
        self.until(lambda: state.home_client.call_async.called)
        self.assertEqual(state.home_client.call_async.call_args.args[0].speed_scale, .05)
        state.home_client.call_async.return_value.set_result(NS(success=True, plan_id='plan1'))
        state.on_guard(NS(data=json.dumps(dict(state.guard_status, state='joint_done',
            epoch=3, plan_id='plan1', purpose='panel_home', target_revision=owner))))
        self.assertEqual(state.phase, 'STOPPING')
        self.assertTrue(self.panel.busy)
        confirmed(state)
        self.until(lambda: not self.panel.busy)
        self.assertIn('已到位并停稳', self.panel.events.queue[-1])
        self.panel.transport.send_frame.assert_not_called()

    def test_owner_lost_between_display_and_click_cannot_issue_raw_movej(self):
        self.assertTrue(self.panel.snapshot()['coordinated'])
        self.lease.close()
        self.panel.submit('home')
        self.assertFalse(self.panel.busy)
        self.assertIn('已取消',self.panel.events.queue[-1])
        self.panel.transport.send_frame.assert_not_called()

    def test_emergency_stop_bypasses_lease_and_withdraws_home(self):
        self.panel.submit('home')
        self.until(lambda: self.state.calibration_return is not None)
        self.panel.emergency_stop()
        self.until(lambda: self.state.phase == 'STOPPING')
        self.panel.transport.send_frame.assert_called_once_with(*COMMANDS['stop'])
        self.state.home_client.call_async.assert_not_called()

    def test_stop_blocks_coordinated_enable_before_requesting_permission(self):
        self.panel.emergency_stop()
        self.panel.submit('enable')
        self.assertFalse(self.panel.busy)
        self.assertIn('退出手柄控制', self.panel.events.queue[-1])
        self.assertIn('先重置，再使能', self.panel.events.queue[-1])
        self.panel.transport.send_frame.assert_called_once_with(*COMMANDS['stop'])

    def test_lost_endpoint_never_falls_back_to_raw_home(self):
        self.state.panel.close()
        self.state.panel = None
        self.panel.submit('home')
        self.until(lambda: not self.panel.busy)
        self.panel.transport.send_frame.assert_not_called()
        self.assertIn('协同中断',self.panel.events.queue[-1])
