"""Raw CAN panel tests; no real interfaces or control frames are used."""
import fcntl
import os
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, call, patch

from scripts.tools.control_panel.core import CanTransport, activate_interface, command_frame, home_frames
from scripts.tools.control_panel.backend import Backend


def wait_for(predicate, seconds=2):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError('operation timed out')


class ProtocolTests(unittest.TestCase):
    def test_active_interface_is_reused_without_configuration(self):
        with patch('scripts.tools.control_panel.core.inspect_interface', return_value=(True, 1000000, 'ERROR-ACTIVE')), \
             patch('subprocess.Popen', side_effect=AssertionError('must not reconfigure')):
            activate_interface('fake_can')

    def test_wrong_bitrate_and_bus_off_never_reset_a_live_interface(self):
        for status in ((True, 500000, 'ERROR-ACTIVE'), (True, 1000000, 'BUS-OFF')):
            with patch('scripts.tools.control_panel.core.inspect_interface', return_value=status), \
                 patch('subprocess.Popen', side_effect=AssertionError('must not reconfigure')):
                with self.assertRaises(RuntimeError):
                    activate_interface('fake_can')

    def test_exact_single_frame_commands(self):
        for name, expected in [('stop', (0x150, '0100000000000000')),
                               ('reset', (0x150, '0200000000000000')),
                               ('enable', (0x471, '0702000000000000'))]:
            identifier, length, payload = struct.unpack('=IB3x8s', command_frame(name))
            self.assertEqual((identifier, length, payload.hex()), (expected[0], 8, expected[1]))
        with self.assertRaises(KeyError):
            command_frame('home')


    def test_home_speed_only_changes_third_byte(self):
        for speed in (1, 5, 10, 20, 100):
            with self.subTest(speed=speed):
                self.assertEqual(home_frames(speed), [
                    (0x151, bytes.fromhex(f'01 01 {speed:02x} 00 00 00 00 00')),
                    (0x155, bytes(8)), (0x156, bytes(8)), (0x157, bytes(8))])
        self.assertEqual(home_frames(), home_frames(10))
        for invalid in (0, -1, 101, 1.5, True, None, '10'):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                Backend('fake_can', demo=True, home_speed=invalid, discover=False)

    def test_transport_sends_only_one_exact_frame_per_click(self):
        sock = Mock(spec=['setsockopt', 'settimeout', 'bind', 'send', 'close'])
        sock.send.side_effect = len
        transport = CanTransport('fake_can', socket_factory=lambda *args: sock)
        sock.send.assert_not_called()
        for action in ('enable', 'stop', 'reset'):
            transport.send(action)
        self.assertEqual(sock.send.call_args_list, [call(command_frame(a)) for a in ('enable', 'stop', 'reset')])
        sock.send.side_effect = None
        sock.send.return_value = 1
        with self.assertRaises(OSError):
            transport.send('enable')
        transport.close()
        sock.close.assert_called_once()

    def test_socket_closed_after_failed_bind(self):
        sock=Mock()
        sock.bind.side_effect=OSError('failed bind')
        with self.assertRaises(OSError):
            CanTransport('fake_can', socket_factory=lambda *args: sock)
        sock.close.assert_called_once()


class BackendTests(unittest.TestCase):
    def setUp(self):
        guard=patch('socket.socket', side_effect=AssertionError('real sockets forbidden'))
        guard.start(); self.addCleanup(guard.stop)
        self.backend=Backend('fake_can', demo=True, discover=False)
        self.addCleanup(self.backend.close)
        self.backend.submit('connect')
        wait_for(lambda: self.backend.connected and not self.backend.busy)

    def test_demo_reset_and_enable_without_real_feedback(self):
        for action in ('reset','enable'):
            self.backend.submit(action)
            wait_for(lambda: not self.backend.busy)
        messages=[]
        while not self.backend.events.empty(): messages.append(self.backend.events.get_nowait())
        self.assertTrue(any('150#0200000000000000' in m for m in messages))
        self.assertTrue(any('471#0702000000000000' in m for m in messages))
        self.assertFalse(hasattr(self.backend, 'bridge'))
        self.assertFalse(hasattr(self.backend, 'feedback'))

    def test_stop_bypasses_pending_work_and_invalidates_older_click(self):
        entered,release=threading.Event(),threading.Event()
        original=self.backend.operate
        def blocked(action,epoch):
            entered.set(); release.wait(2)
            original(action,epoch)
        self.backend.operate=blocked
        self.backend.submit('enable')
        self.assertTrue(entered.wait(1))
        self.backend.emergency_stop()
        wait_for(lambda: any('150#01' in m for m in list(self.backend.events.queue)))
        release.set()
        wait_for(lambda: not self.backend.busy)
        messages=list(self.backend.events.queue)
        self.assertFalse(any('471#' in m for m in messages))
        self.backend.operate=original
        self.backend.submit('enable')
        self.assertFalse(self.backend.busy)
        self.assertIn('先重置，再使能', self.backend.events.queue[-1])
        self.backend.submit('reset')
        wait_for(lambda: not self.backend.busy)
        self.assertFalse(any('471#' in m for m in self.backend.events.queue))
        self.backend.submit('enable')
        wait_for(lambda: not self.backend.busy)
        self.assertTrue(any('471#' in m for m in list(self.backend.events.queue)))


class DiscoveryAndMotionTests(unittest.TestCase):
    healthy = (True, 1000000, 'ERROR-ACTIVE')

    def setUp(self):
        # Keep even the lock files away from physical CAN ports.
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.lock_dir = Path(directory.name)
        lock_root = patch('scripts.tools.control_panel.backend.Path', return_value=self.lock_dir)
        lock_root.start()
        self.addCleanup(lock_root.stop)
        self.socket_guard = patch('socket.socket', side_effect=AssertionError('real socket forbidden'))
        self.socket_guard.start()
        self.addCleanup(self.socket_guard.stop)
        self.factory = patch('scripts.tools.control_panel.backend.CanTransport', side_effect=lambda port: Mock(port=port))
        self.transport_factory = self.factory.start()
        self.addCleanup(self.factory.stop)
        self.activation = patch('scripts.tools.control_panel.backend.activate_interface', side_effect=AssertionError('no activation expected'))
        self.activation.start()
        self.addCleanup(self.activation.stop)

    def backend(self, channel=None, **kwargs):
        backend = Backend(channel, discover=False, **kwargs)
        self.addCleanup(backend.close)
        return backend

    def test_single_active_port_auto_attaches_without_any_command(self):
        backend = self.backend()
        backend.refresh_interfaces({'can0': self.healthy})
        self.assertEqual(backend.channel, 'can0')
        self.assertTrue(backend.connected)
        self.transport_factory.assert_called_once_with('can0')
        backend.transport.send_frame.assert_not_called()
        backend.refresh_interfaces({'can0': self.healthy})
        self.transport_factory.assert_called_once()

    def test_multiple_ports_require_selection_and_missing_saved_port_never_falls_back(self):
        backend = self.backend()
        backend.refresh_interfaces({'can0': self.healthy, 'can1': self.healthy})
        self.assertIsNone(backend.channel)
        backend.refresh_interfaces({'can1': self.healthy})
        self.assertIsNone(backend.channel)
        backend.select('can1')
        backend.refresh_interfaces({'can1': self.healthy})
        self.assertTrue(backend.connected)
        saved = self.backend('can9')
        saved.refresh_interfaces({'can0': self.healthy})
        self.assertEqual(saved.channel, 'can9')
        self.assertFalse(saved.connected)

    def test_down_bad_rate_bus_off_do_not_auto_attach_or_reconfigure(self):
        for status in ((False, 1000000, 'STOPPED'), (True, 500000, 'ERROR-ACTIVE'),
                       (True, 1000000, 'BUS-OFF'), (True, 1000000, 'ERROR-PASSIVE')):
            backend = self.backend('can0')
            backend.refresh_interfaces({'can0': status})
            self.assertFalse(backend.connected)
            self.assertEqual(backend.snapshot()['can_connect'], not status[0])
        self.transport_factory.assert_not_called()

    def test_each_button_sends_only_its_own_frames(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        send = backend.transport.send_frame
        for action, name, expected in [
            ('enable', '使能', [call(0x471, bytes.fromhex('0702000000000000'))]),
            ('home', '回零', [call(0x151, bytes.fromhex('01010A0000000000')),
                             call(0x155, bytes(8)), call(0x156, bytes(8)), call(0x157, bytes(8))]),
            ('reset', '重置', [call(0x150, bytes.fromhex('0200000000000000'))]),
            ('stop', '阻尼急停', [call(0x150, bytes.fromhex('0100000000000000'))]),
        ]:
            with self.subTest(action=action):
                send.reset_mock()
                if action == 'stop':
                    backend.emergency_stop()
                else:
                    backend.submit(action)
                    wait_for(lambda: not backend.busy)
                self.assertEqual(send.call_args_list, expected)
                actual = [f'{c.args[0]:03X}#{c.args[1].hex().upper()}' for c in send.call_args_list]
                self.assertEqual(backend.events.queue[-1].splitlines(), [f'{name}指令已发送', *actual])

    def test_custom_speed_applies_only_to_home(self):
        backend = self.backend('can0', home_speed=5)
        backend.refresh_interfaces({'can0': self.healthy})
        for action in ('enable', 'home'):
            backend.submit(action)
            wait_for(lambda: not backend.busy)
        self.assertEqual(backend.transport.send_frame.call_args_list, [
            call(0x471, bytes.fromhex('0702000000000000')),
            call(0x151, bytes.fromhex('0101050000000000')),
            call(0x155, bytes(8)), call(0x156, bytes(8)), call(0x157, bytes(8))])
        self.assertEqual(backend.events.queue[-1].splitlines()[1], '151#0101050000000000')

    def test_first_home_after_reset_separates_mode_from_one_target_group(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        timeline = []
        backend.transport.send_frame.side_effect = lambda key, data: timeline.append(key)
        with patch.object(backend.cancel, 'wait', side_effect=lambda delay: timeline.append(('wait', delay))):
            for action in ('reset', 'enable', 'home'):
                backend.submit(action)
                wait_for(lambda: not backend.busy)
        self.assertEqual(timeline, [
            0x150, ('wait', 1.0), 0x471,
            0x151, ('wait', 0.100), 0x155, 0x156, 0x157,
        ])
        self.assertEqual(backend.events.queue[-1].splitlines()[0], '回零指令已发送')

    def test_cancel_during_mode_change_suppresses_all_joint_targets(self):
        for action in ('stop', 'switch', 'close'):
            with self.subTest(action=action):
                backend = self.backend('can0')
                ports = {'can0': self.healthy, 'can1': self.healthy}
                backend.refresh_interfaces(ports)
                original = backend.transport
                waiting = threading.Event()
                wait_for_cancel = backend.cancel.wait

                def pause(delay):
                    waiting.set()
                    return wait_for_cancel(1.0)

                with patch.object(backend.cancel, 'wait', side_effect=pause):
                    backend.submit('home')
                    self.assertTrue(waiting.wait(1))
                    if action == 'stop':
                        backend.emergency_stop()
                    elif action == 'switch':
                        backend.select('can1')
                        backend.refresh_interfaces(ports)
                    else:
                        backend.close()
                    # Switching ports clears busy before the worker returns.
                    if action == 'switch':
                        backend.submit('enable')
                        wait_for(lambda: not backend.busy)
                        backend.transport.send_frame.assert_called_once_with(0x471, bytes.fromhex('0702000000000000'))
                    else:
                        wait_for(lambda: not backend.busy)
                expected = [0x151, 0x150] if action == 'stop' else [0x151]
                self.assertEqual([c.args[0] for c in original.send_frame.call_args_list], expected)
                self.assertFalse(any('回零指令已发送' in msg for msg in backend.events.queue))

    def test_no_commands_queued_while_disconnected_or_sent_on_close(self):
        backend = self.backend('can0')
        for action in ('home', 'reset', 'enable'):
            backend.submit(action)
        backend.emergency_stop()
        self.assertTrue(backend.jobs.empty())
        backend.refresh_interfaces({'can0': self.healthy})
        transport = backend.transport
        backend.close()
        transport.send_frame.assert_not_called()
        transport.close.assert_called_once()

    def test_stop_write_failure_is_visible_and_not_retried(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        send = backend.transport.send_frame
        send.side_effect = OSError('bus down')
        backend.emergency_stop()
        send.assert_called_once_with(0x150, bytes.fromhex('0100000000000000'))
        self.assertIn('阻尼急停发送失败', backend.events.queue[-1])
        self.assertIn('bus down', backend.events.queue[-1])

    def test_stop_requires_successful_reset_on_the_same_port_before_enable(self):
        ports = {'can0': self.healthy, 'can1': self.healthy}
        backend = self.backend('can0')
        backend.refresh_interfaces(ports)
        backend.emergency_stop()
        backend.submit('enable')
        self.assertIn('先重置，再使能', backend.events.queue[-1])
        backend.transport.send_frame.assert_called_once_with(0x150, bytes.fromhex('0100000000000000'))

        backend.select('can1')
        backend.refresh_interfaces(ports)
        backend.submit('enable')
        wait_for(lambda: not backend.busy)
        backend.transport.send_frame.assert_called_once_with(0x471, bytes.fromhex('0702000000000000'))

        backend.select('can0')
        backend.refresh_interfaces(ports)
        send = backend.transport.send_frame
        send.side_effect = OSError('bus down')
        backend.submit('reset')
        wait_for(lambda: not backend.busy)
        self.assertIn('重置发送失败', backend.events.queue[-1])
        send.side_effect = None
        backend.submit('enable')
        self.assertIn('先重置，再使能', backend.events.queue[-1])
        send.assert_called_once_with(0x150, bytes.fromhex('0200000000000000'))

    def test_partial_write_failure_is_reported_without_retry(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        send = backend.transport.send_frame
        send.side_effect = [None, OSError('write error')]
        backend.submit('home')
        wait_for(lambda: not backend.busy)
        self.assertEqual([c.args[0] for c in send.call_args_list], [0x151, 0x155])
        self.assertIn('发送失败（第 2/4 帧）', backend.events.queue[-1])
        self.assertFalse(any('指令已发送' in msg for msg in backend.events.queue))

    def test_port_in_use_rejects_ordinary_commands_but_allows_stop(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        with (self.lock_dir / f'piper_can_{os.getuid()}_can0.lock').open('a') as lease:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            for action in ('enable', 'reset', 'home'):
                backend.submit(action)
                wait_for(lambda: not backend.busy)
                self.assertIn('占用', backend.events.queue[-1])
            backend.transport.send_frame.assert_not_called()
            backend.emergency_stop()
            backend.transport.send_frame.assert_called_once_with(0x150, bytes.fromhex('0100000000000000'))

    def test_stop_cancels_remaining_home_frames(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        original = backend.send_frame
        def blocked(identifier, payload, epoch):
            if identifier == 0x156:
                entered.set()
                release.wait(2)
            return original(identifier, payload, epoch)
        backend.send_frame = blocked
        backend.submit('home')
        self.assertTrue(entered.wait(1))
        backend.emergency_stop()
        wait_for(lambda: any('150#01' in m for m in list(backend.events.queue)))
        release.set()
        wait_for(lambda: not backend.busy)
        self.assertEqual([c.args[0] for c in backend.transport.send_frame.call_args_list], [0x151, 0x155, 0x150])
        self.assertFalse(any('回零指令已发送' in m for m in backend.events.queue))

    def test_switch_cancels_pending_home_without_sending_on_new_port(self):
        backend = self.backend('can0')
        ports = {'can0': self.healthy, 'can1': self.healthy}
        backend.refresh_interfaces(ports)
        old = backend.transport
        old_epoch = backend.epoch
        backend.select('can1')
        backend.refresh_interfaces(ports)
        old.close.assert_called_once()
        with self.assertRaises(InterruptedError):
            backend.operate('home', old_epoch)
        old.send_frame.assert_not_called()
        backend.transport.send_frame.assert_not_called()
        backend.submit('enable')
        wait_for(lambda: not backend.busy)
        backend.transport.send_frame.assert_called_once_with(0x471, bytes.fromhex('0702000000000000'))

    def test_unplug_discards_queued_operation_and_does_not_replay_on_reconnect(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': self.healthy})
        epoch, old = backend.epoch, backend.transport
        backend.refresh_interfaces({})
        self.assertFalse(backend.connected)
        old.close.assert_called_once()
        backend.refresh_interfaces({'can0': self.healthy})
        with self.assertRaises(InterruptedError):
            backend.operate('enable', epoch)
        backend.transport.send_frame.assert_not_called()

    def test_port_enumeration_filters_non_can(self):
        import json
        from types import SimpleNamespace
        from scripts.tools.control_panel.core import list_interfaces
        links = [{'ifname': 'eth0', 'flags': ['UP']},
                 {'ifname': 'can7', 'ifindex': 77, 'flags': ['UP'], 'linkinfo': {'info_kind': 'can',
                  'info_data': {'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}}}}]
        with patch('subprocess.run', return_value=SimpleNamespace(returncode=0, stdout=json.dumps(links))):
            self.assertEqual(list_interfaces(), {'can7': (*self.healthy, 77)})

    def test_same_name_replug_rebinds_socket_and_cancels_old_commands(self):
        backend = self.backend('can0')
        backend.refresh_interfaces({'can0': (*self.healthy, 19)})
        old, epoch = backend.transport, backend.epoch
        backend.refresh_interfaces({'can0': (*self.healthy, 23)})
        self.assertTrue(backend.connected)
        self.assertEqual(backend.interface_index, 23)
        old.close.assert_called_once()
        self.assertIsNot(backend.transport, old)
        with self.assertRaises(InterruptedError):
            backend.operate('enable', epoch)
        backend.transport.send_frame.assert_not_called()

    def test_scan_started_before_connection_cannot_disconnect_new_socket(self):
        backend = self.backend('can0')
        down = {'can0': (False, 1000000, 'STOPPED', 19)}
        backend.refresh_interfaces(down)
        scan_revision = backend.link_revision
        # A manual activation finishes while the previous scan is in flight.
        backend.refresh_interfaces({'can0': (*self.healthy, 19)})
        transport = backend.transport
        backend.refresh_interfaces(down, scan_revision)
        self.assertTrue(backend.connected)
        self.assertIs(backend.transport, transport)
        transport.close.assert_not_called()

    def test_unselected_port_change_does_not_repeat_selected_port_error(self):
        backend = self.backend('can0')
        down = (False, 1000000, 'STOPPED')
        backend.refresh_interfaces({'can0': down, 'can1': self.healthy})
        backend.refresh_interfaces({'can0': down})
        messages = list(backend.events.queue)
        self.assertEqual(sum('未启用' in m for m in messages), 1)


if __name__ == '__main__':
    unittest.main()
