"""Offline bridge checks. Fakes delay delivery independently of service completion."""
import json
from concurrent.futures import Future
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from piper_servo_tracking.msg import GamepadInput
from scripts.tools.gamepad_control.ros_bridge import GamepadBridge


class QueuedFuture(Future):
    """Model a ROS executor which has not dispatched the done callback yet."""
    def add_done_callback(self, callback):
        self.callback = callback

    def deliver(self):
        self.callback(self)


class BridgeUpgradeTests(unittest.TestCase):
    def setUp(self):
        self.bridge = object.__new__(GamepadBridge)
        self.bridge.pending = {}
        self.bridge.last_reply = ''
        self.bridge.status = self.bridge.guard = {}
        self.bridge.status_received = self.bridge.guard_received = self.bridge.selection_ack = 0.
        self.client = Mock()
        self.client.service_is_ready.return_value = True
        self.client.call_async.side_effect = lambda _: QueuedFuture()
        self.bridge.tcp_client = self.client
        self.bridge.request_clients = dict.fromkeys(GamepadBridge.SERVICES, self.client)
        clock = patch('scripts.tools.gamepad_control.ros_bridge.time')
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.clock.monotonic.return_value = 20.
        self.clock.time.return_value = 1000.

    def test_delayed_cancellation_keeps_new_selection(self):
        old, new = Mock(), Mock()
        first = self.bridge.select_tcp('A', old)
        self.clock.monotonic.return_value = 23.
        second = self.bridge.select_tcp('B', new)
        self.assertTrue(first.cancelled())
        self.client.remove_pending_request.assert_called_once_with(first)
        self.assertFalse(old.call_args.args[0])
        self.assertIn('超时', old.call_args.args[1])
        first.deliver()
        self.assertIs(self.bridge.pending['select_tcp'][0], second)
        old.assert_called_once()
        new.assert_not_called()
        second.set_result(NS(success=True, message='B'))
        second.deliver()
        new.assert_called_once_with(True, 'B')
        self.assertEqual(self.bridge.last_reply, 'B')
        self.assertEqual(self.bridge.selection_ack, 23.)
        self.assertFalse(self.bridge.pending)

    def test_queued_success_is_not_delivered_after_timeout(self):
        old, new = Mock(), Mock()
        first = self.bridge.request('start', old)
        first.set_result(NS(success=True, message='过时回复'))
        self.clock.monotonic.return_value = 24.
        second = self.bridge.request('start', new)
        first.deliver()
        old.assert_called_once()
        self.assertFalse(old.call_args.args[0])
        new.assert_not_called()
        self.assertIs(self.bridge.pending['start'][0], second)
        self.assertNotIn('过时回复', self.bridge.last_reply)

    def test_callback_past_deadline_does_not_confirm_selection(self):
        callback = Mock()
        first = self.bridge.select_tcp('A', callback)
        first.set_result(NS(success=True, message='过时回复'))
        self.clock.monotonic.return_value = 23.01
        first.deliver()
        self.assertFalse(callback.call_args.args[0])
        self.assertFalse(self.bridge.selection_ack)
        self.assertFalse(self.bridge.pending)

    def test_immediate_cancel_callback_notifies_once_and_allows_retry(self):
        self.client.call_async.side_effect = lambda _: Future()
        callback = Mock(side_effect=lambda *args: self.bridge.request('recover'))
        first = self.bridge.request('recover', callback)
        self.clock.monotonic.return_value = 24.
        self.bridge._expire_pending()
        callback.assert_called_once()
        self.assertTrue(first.cancelled())
        self.assertIsNot(self.bridge.pending['recover'][0], first)

    def test_repeat_stop_sends_both_and_ignores_late_reply(self):
        first = self.bridge.request('stop')
        first.set_result(NS(success=False, message='过时失败'))
        second = self.bridge.request('stop')
        self.assertEqual(self.client.call_async.call_count, 2)
        second.set_result(NS(success=True, message='停止已受理'))
        second.deliver()
        first.deliver()
        self.assertEqual(self.bridge.last_reply, '停止已受理')

    def test_selection_waits_for_new_source_sample_after_ack(self):
        self.bridge.on_status(NS(data='{"state":"ARMED","published_wall_s":999.9}'))
        self.assertAlmostEqual(self.bridge.status_received, 19.9)
        result = self.bridge.select_tcp('B')
        result.set_result(NS(success=True, message='B'))
        result.deliver()
        self.clock.monotonic.return_value = 20.02
        self.clock.time.return_value = 1000.02
        self.bridge.on_status(NS(data='{"state":"ARMED","published_wall_s":999.99}'))
        self.assertLess(self.bridge.status_received, self.bridge.selection_ack)
        self.bridge.on_status(NS(data='{"state":"ARMED","published_wall_s":1000.01}'))
        self.assertGreater(self.bridge.status_received, self.bridge.selection_ack)

    def test_client_send_failure_does_not_leave_pending(self):
        self.client.call_async.side_effect = RuntimeError('disconnected')
        report = Mock()
        self.assertIsNone(self.bridge.select_tcp('A', report))
        self.assertFalse(report.call_args.args[0])
        self.assertIn('disconnected', report.call_args.args[1])
        self.assertFalse(self.bridge.pending)

    def test_bad_payload_does_not_refresh_status_or_guard(self):
        for handle in (self.bridge.on_status, self.bridge.on_guard):
            handle(NS(data='{"state":"WAITING"}'))
        self.clock.monotonic.return_value = 21.
        for handle in (self.bridge.on_status, self.bridge.on_guard):
            for data in ('[]', 'true', 'null', '"running"', '{', '{}', '{"state":25}',
                         '{"state":"ARMED","stop_confirmed":"false"}'):
                handle(NS(data=data))
        self.assertEqual(self.bridge.status_received, 20.)
        self.assertEqual(self.bridge.guard_received, 20.)
        self.assertEqual(self.bridge.guard, {'state':'WAITING'})
        self.assertEqual(self.bridge.status, {'state':'WAITING'})

    def test_input_age_includes_transport_delay(self):
        msg = GamepadInput(connected=True, generation=2, sequence=45)
        msg.header.stamp.sec = 9
        msg.header.stamp.nanosec = 750_000_000
        bridge = NS(get_clock=Mock())
        bridge.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
        GamepadBridge.on_input(bridge, msg)
        self.assertAlmostEqual(bridge.input['received_at'], 19.75)
        msg.header.stamp.sec = 11
        GamepadBridge.on_input(bridge, msg)
        self.assertIsNone(bridge.input)
        msg.connected = False
        GamepadBridge.on_input(bridge, msg)
        self.assertFalse(bridge.input['connected'])

    def test_bad_step_or_tcp_does_not_renew_state(self):
        for bad in (dict(step_settings={}), dict(step=dict(length=1, progress=0)),
                    dict(active_tcp={'name':'bad'}, builtin_tcps=[]), dict(speed_scale=float('nan'))):
            self.bridge.on_status(NS(data=json.dumps(dict(state='WAITING', **bad))))
        self.assertFalse(self.bridge.status_received)
        self.bridge.on_status(NS(data=json.dumps(dict(state='ACTIVE', step=None, feedback=None,
            step_settings=dict(enabled=False, linear_m=.001, angular_rad=.017)))))
        self.assertEqual(self.bridge.status_received, 20.)

    def test_stale_or_malformed_backend_does_not_replace_newer_state(self):
        self.bridge.on_status(NS(data='{"state":"LOCKED","published_wall_s":999.9}'))
        for stamp in (998., 999.8, 999.9, 1001., None, '999', float('nan')):
            self.bridge.on_status(NS(data=json.dumps(dict(state='WAITING', published_wall_s=stamp))))
        self.bridge.on_status(NS(data='{"state":"WAITING","feedback":{"xyz_m":[]}}'))
        self.assertEqual(self.bridge.status['state'], 'LOCKED')
        self.assertAlmostEqual(self.bridge.status_received, 19.9)
