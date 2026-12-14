"""One-shot MIT feedback and wire regression. No CAN device access."""
import math
import unittest
from unittest.mock import patch
from scripts.tools.control_panel import mit_home as home
from tests.test_control_panel_mit_home import Feedback

EXPECTED = [(0x151, bytes.fromhex('010632AD00000000'))] + [
    (key, bytes.fromhex('7FFF7FF01883C7FF')) for key in range(0x15A, 0x160)]
START = list(map(math.radians, [0, -3.260, 2.399, .843, 23.569, .351]))


class MitOnceTests(unittest.TestCase):
    def test_wire_matches_six_v188_move_mit_calls(self):
        import importlib.util
        if importlib.util.find_spec('pyAgxArm') is None:
            self.skipTest('SDK parity requires project Python')
        from pyAgxArm import PiperFW
        from scripts.task.common.piper_l import create_piper_l
        from unittest.mock import Mock
        with patch('socket.socket', side_effect=AssertionError('offline only')):
            arm = create_piper_l(firmware_profile=PiperFW.V188, channel='mock')
            sink = Mock()
            arm.get_context().comm = sink
            with patch('time.monotonic', return_value=10.):
                for j in range(1, 7):
                    arm.move_mit(joint_index=j, p_des=0., v_des=0., kp=3., kd=.15, t_ff=0.)
            wire = [(c.args[0].arbitration_id, bytes(c.args[0].data)) for c in sink.send.call_args_list]
        fake = Feedback(START)
        fake.run(mode='mit')
        self.assertEqual(fake.sent, wire)
        self.assertEqual(wire, EXPECTED)

    def test_delayed_response_and_busy_status_do_not_repeat(self):
        class Busy(Feedback):
            def receive(self):
                frame = super().receive()
                if frame and frame[0] == 0x2A1:
                    return 0x2A1, bytes([1,0,6,0,1,0,0,0])
                return frame
        fake = Busy(START, lag=.65)
        with patch.object(home, 'servo_step', side_effect=AssertionError('no ramp')):
            report = fake.run(mode='mit')
        self.assertEqual(fake.sent, EXPECTED)
        self.assertEqual((report['kp'], report['kd']), (3., .15))
        self.assertEqual(report['motion_status'], 1)
        self.assertEqual(report['stage'], 'complete')
        self.assertGreaterEqual(report['elapsed_s'], .95)

    def test_trajectory_gains_unchanged(self):
        self.assertEqual(home.mit_payload(0., 0.).hex(), '7fff7ff0519477ff')

    def test_bounds(self):
        for angle in (-3.3, -3.301):
            fake = Feedback([0.,math.radians(angle),0.,0.,0.,0.])
            if angle == -3.3:
                fake.run(mode='mit')
                self.assertEqual(fake.sent, EXPECTED)
            else:
                with self.assertRaisesRegex(RuntimeError, 'J2 实测角超限'):
                    fake.run(mode='mit')
                self.assertFalse(fake.sent)

    def test_no_speed_or_js(self):
        for mode, speed in [('mit', 10), ('js', None)]:
            fake = Feedback(START)
            with self.assertRaises(ValueError):
                fake.run(speed, mode=mode)
            self.assertFalse(fake.sent)

    def test_no_retry_when_stalled_or_feedback_fails(self):
        for fault in ('stalled', 'missing', 'status', 'motor', 'mode', 'larger_offset'):
            with self.subTest(fault=fault):
                fake = Feedback(START, fault=fault)
                with self.assertRaises(RuntimeError):
                    fake.run(mode='mit')
                self.assertEqual(fake.sent, EXPECTED + [home.COMMANDS['stop']])

    def test_echo_and_contending_control(self):
        class Echo(Feedback):
            def receive(self):
                if self.sent and self.pending:
                    self.t += .0001
                    return self.pending.pop(0)
                return super().receive()
        fake = Echo(START)
        fake.pending = EXPECTED.copy()
        fake.run(mode='mit')
        self.assertEqual(fake.sent, EXPECTED)
        fake = Echo(START)
        fake.pending = EXPECTED + [EXPECTED[1]]
        with self.assertRaisesRegex(RuntimeError, '冲突'):
            fake.run(mode='mit')
        self.assertEqual(fake.sent, EXPECTED + [home.COMMANDS['stop']])

    def test_partial_failure_stops(self):
        class Broken(Feedback):
            def send(self, key, data):
                if key == 0x15C:
                    raise RuntimeError('write')
                super().send(key, data)
        fake = Broken(START)
        with self.assertRaisesRegex(RuntimeError, 'write'):
            fake.run(mode='mit')
        self.assertEqual(fake.sent, EXPECTED[:3] + [home.COMMANDS['stop']])

    def test_explicit_mit_button_sends_one_group_and_saves_report(self):
        import json
        import os
        from pathlib import Path
        import tempfile
        from tests.test_control_panel import wait_for
        from tests.test_control_panel_recovery import Controller
        from scripts.tools.control_panel.backend import Backend
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtWidgets
        from scripts.tools.control_panel.app import Panel

        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        app.setQuitOnLastWindowClosed(False)
        controller = Controller()
        controller.stopped = False
        controller.mode = 6
        controller.enabled = True
        controller.mode_count = 2
        port = f'offline_mit_{os.getpid()}'
        lease = Path('/tmp')/f'piper_can_{os.getuid()}_{port}.lock'
        self.addCleanup(lease.unlink, missing_ok=True)
        with (tempfile.TemporaryDirectory() as tmp, patch.object(home, 'LOG_DIR', Path(tmp)),
              patch('socket.socket', side_effect=AssertionError('No CAN')),
              patch('scripts.tools.control_panel.backend.CanFeedback', controller.reader),
              patch('scripts.tools.control_panel.backend.CanTransport', return_value=controller)):
            backend = Backend(port, discover=False, home_mode="mit")
            backend.refresh_interfaces({port: (True, 1000000, 'ERROR-ACTIVE')})
            panel = Panel(backend)
            try:
                self.assertIn('MIT 单次', panel.home.text())
                self.assertEqual(controller.sent, [])
                panel.home.click()
                wait_for(lambda: not backend.busy, seconds=4)
                panel.refresh()
                report = json.loads(next(Path(tmp).glob('*.json')).read_text())
                self.assertTrue(report['success'], report.get('error'))
                self.assertEqual(controller.sent, EXPECTED)
                self.assertEqual(report['groups'], 1)
                self.assertEqual(report['mode_frames'], 1)
                self.assertIn('MIT 回零已确认到位', panel.status.text())
            finally:
                panel.close()
                backend.close()
                app.processEvents()
