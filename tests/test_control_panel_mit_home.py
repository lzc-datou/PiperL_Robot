"""Deterministic closed-loop MIT homing regressions, no transport or hardware."""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch

from scripts.tools.control_panel import mit_home as home
from scripts.tools.control_panel.backend import Backend
from scripts.tools.control_panel.recovery import State


class Feedback:
    """One ten-frame cycle per 10 ms. Model adjustable transport delay, not motor dynamics."""
    def __init__(self, start, lag=0., fault=None):
        self.q = list(start)
        self.lag = lag
        self.fault = fault
        self.fifo = deque()
        self.targets = list(start)
        self.t = 10.
        self.index = 0
        self.sent = []
        self.mode_times = []
        self.ids = (0x2A1, *range(0x261, 0x267), 0x2A5, 0x2A6, 0x2A7)
        self.state = State()
        self.metrics = {}

    def receive(self):
        self.t += .001
        key = self.ids[self.index]
        self.index = (self.index+1)%10
        active = bool(self.sent)
        while self.fifo and self.fifo[0][0] <= self.t:
            _, q = self.fifo.popleft()
            if self.fault != 'stalled':
                if self.fault == 'stalled_j6':
                    q[5] = self.q[5]
                if self.fault == 'stalled_j3':
                    q[2] = self.q[2]
                    # Independent high-speed feedback must not authorize progress.
                    self.state.update((0x253, struct.pack('>hhi', -14, -791, -123)))
                if self.fault == 'j3_residual':
                    q[2] = max(math.radians(1.15), q[2])
                self.q = q
        if self.fault == 'other' and not active and key == 0x2A6:
            return 0x15A, bytes(8)
        if key == 0x2A1:
            if active and self.fault == 'mode':
                return key, bytes([1,0,1,0,0,0,0,0])
            if active and self.fault == 'status':
                return None
            return key, bytes([1,0,6,0,0,0,0,0])
        if key < 0x267:
            if key == 0x262 and active and self.fault == 'motor':
                return None
            return key, bytes([0,0,0,0,0,0x40,0,0])
        if active and self.fault == 'missing' and key == 0x2A6:
            return None
        j = 2*(key-0x2A5)
        pair = [round(math.degrees(v)*1000) for v in self.q[j:j+2]]
        if active and self.fault in ('offset', 'larger_offset') and j==0:
            pair[0] = max(600 if self.fault == 'offset' else 800, pair[0])
        return key, struct.pack('>ii', *pair)

    def send(self, key, data):
        self.sent.append((key, data))
        if key == 0x150:
            return
        if key == 0x151:
            if data != bytes.fromhex('010632AD00000000'):
                raise AssertionError('Unexpected MIT mode')
            self.mode_times.append(self.t)
            return
        if not 0x15A <= key <= 0x15F or not self.mode_times:
            raise AssertionError('Expected mode followed by MIT axis frames')
        self.targets[key-0x15A] = int.from_bytes(data[:2],'big')*25/65535 - 12.5
        if key == 0x15F:
            self.fifo.append((self.t+self.lag, self.targets.copy()))

    def run(self, speed=home.DEFAULT_SPEED, *, mode='trajectory'):
        with patch('time.monotonic',side_effect=lambda:self.t):
            for _ in range(10):
                self.state.update(self.receive())
            home.run_home(self,self.state,self.send,lambda:None,speed,lambda text:None,report=self.metrics,home_mode=mode)
        return self.metrics


class HomingTests(unittest.TestCase):
    def test_j2_home_lower_bound(self):
        for mdeg in (-3260, -3299, -3300, -3301):
            with self.subTest(mdeg=mdeg):
                fake = Feedback([0., math.radians(mdeg / 1000), 0., 0., 0., 0.])
                result = fake.run()
                self.assertEqual(result['stage'], 'complete')
                self.assertEqual(result['initial_outside_joints'], [2] if mdeg < -3300 else [])

    def test_servo_step_limits_and_feedback(self):
        for q in (-1.3, .00001, .07, 1.):
            for cap in (.01, .34, 1.):
                ref, v = q, 0.
                for tick in range(16000):
                    dt = (.01, .011, .012)[tick % 3]
                    p, speed = home.servo_step(ref, ref, v, cap, dt)
                    self.assertLessEqual(abs(speed), cap+1e-12)
                    self.assertLessEqual(abs(speed-v), home.ACCELERATION*dt+1e-12)
                    self.assertLessEqual(abs(p-ref), cap*dt+1e-12)
                    self.assertGreaterEqual(p*q, 0.)
                    self.assertLessEqual(abs(p), abs(ref))
                    ref, v = p, speed
                    if not ref and not v:
                        break
                self.assertEqual((ref, v), (0., 0.))
        self.assertEqual(home.servo_step(.59, .5, 0., .3, .01), (.5, 0.))
        self.assertLess(home.servo_step(.5, .5, 0., .3, .01)[0], .5)

    def test_run_with_delayed_feedback(self):
        for lag in (0.,.12,.22):
            with self.subTest(lag=lag):
                machine=Feedback([0.,math.pi/2,-1.,.3,.5,.2],lag)
                metrics=machine.run()
                self.assertEqual(metrics['stage'],'complete')
                self.assertLess(metrics['peak_error_rad'],home.FOLLOWING_ERROR)
                self.assertLess(max(map(abs,machine.q)),home.HOME_TOLERANCE)
                self.assertLess(metrics['elapsed_s'],14.)
                self.assertEqual(machine.sent[0], home.MIT_MODE_FRAME)
                axes = [k for k, d in machine.sent if k != 0x151]
                self.assertEqual(axes, list(range(0x15A,0x160))*metrics['groups'])
                self.assertEqual(len(machine.mode_times), metrics['mode_frames'])
                for a,b in zip(machine.mode_times, machine.mode_times[1:]):
                    self.assertTrue(.1 <= b-a <= .112)
                self.assertLess(machine.t-machine.mode_times[-1], .125)
                self.assertGreaterEqual(metrics['elapsed_s'],max(metrics['joint_zero_sent_s'])-metrics['first_group_s']+.29)
                if lag == .22:
                    self.assertGreater(metrics['slowed_groups'],0)
                if lag == 0:
                    self.assertLess(metrics['elapsed_s'],7.)

    def test_faults_stop_and_identify_reason(self):
        for fault,reason in [('missing','0x2A6'),('status','状态反馈超时'),('motor','J2 驱动反馈超时'),
                             ('stalled','跟随'),('offset','到位超时'),('mode','模式未就绪'),
                             ('larger_offset','J1 未向零位推进')]:
            with self.subTest(fault=fault):
                machine=Feedback([.7]*2+[-.2,0.,0.,0.],fault=fault)
                with self.assertRaisesRegex(RuntimeError,reason):
                    machine.run()
                self.assertEqual(machine.sent[-1],home.COMMANDS['stop'])
                self.assertEqual(machine.sent.count(home.COMMANDS['stop']),1)

    def test_default_peak_is_limited_by_each_joint_and_explicit_speed_overrides(self):
        from scripts.task.servo_tracking.core import HARDWARE_JOINT_SPEED_LIMITS
        for j, limit in enumerate(HARDWARE_JOINT_SPEED_LIMITS):
            self.assertAlmostEqual(home.NOMINAL_CAPS[j], limit*.1)
        self.assertEqual(home.servo_caps(None), home.NOMINAL_CAPS)
        self.assertEqual(home.servo_caps(30), (.30,)*6)
        for bad in (False, 0, 101, 30.5):
            with self.assertRaises(ValueError):
                home.servo_caps(bad)

    def test_slow_tracking_is_relative_to_issued_per_axis_progress(self):
        for sign in (1, -1):
            windows = [None]*6
            for tick in range(101):
                q = sign*math.radians(4-.003*tick)
                ref = q-sign*math.radians(.75)
                self.assertEqual(home._blocked_joints(windows, tick/100, [q]*6, [ref]*6), [])
            # Freezing one joint cannot be masked by the other five.
            for tick in range(1, 27):
                delta = sign*math.radians(.003*tick)
                blocked = home._blocked_joints(windows, 1+tick/100,
                    [q-delta]*5+[q], [ref-delta]*6)
                if blocked:
                    break
            self.assertEqual(blocked, [5])
            self.assertIn(tick, (25, 26))

    def test_stall_rejects_noise_reverse_lag_growth_and_static_target(self):
        rad = math.radians
        windows = [None]*6
        refs = [3.25]*3+[3., 0., 3.25]
        home._blocked_joints(windows, 0., [rad(4)]*6, list(map(rad, refs)))
        actual = [3.995, 4.075, 3.97, 3.925, 3.925, 3.925]
        target = [3.245, 3.175, 3.175, 3., 0., 3.175]
        self.assertEqual(home._blocked_joints(windows, .25, list(map(rad, actual)),
                                              list(map(rad, target))), [0,1,2,3,4])

    def test_logged_pose_latency_and_stall(self):
        start = list(map(math.radians, [0., -1.646, 2.295, 15.455, 24.630, 22.510]))
        for lag in (0., .12, .22):
            metrics = Feedback(start, lag).run()
            self.assertLess(metrics['first_group_s'], .15)
            self.assertLess(metrics['first_motion_s'], .27 + lag)
            self.assertNotIn('planned_s', metrics)
            self.assertLess(metrics['settled_s'], 2.05 + 4*lag)
            self.assertGreaterEqual(metrics['settled_s']-metrics['in_tolerance_s'], .3)
            self.assertLess(metrics['peak_error_rad'], home.FOLLOWING_ERROR)
            self.assertGreater(metrics['peak_displacement_rad'][4], .42)
            self.assertGreater(len(metrics['samples']), 10)
        for fault, joint in [('stalled', 5), ('stalled_j6', 6)]:
            frozen = Feedback(start, fault=fault)
            with self.assertRaisesRegex(RuntimeError, f'J{joint} 未向零位推进'):
                frozen.run()
            self.assertEqual(frozen.metrics['stage'], 'stalled')
            self.assertEqual(frozen.metrics['stalled_joint'], joint)
            self.assertLess(frozen.metrics['elapsed_s'], .55)
            self.assertEqual(frozen.sent[-1], home.COMMANDS['stop'])
            self.assertEqual(frozen.metrics['peak_displacement_rad'][joint-1], 0.)
            if fault == 'stalled':
                self.assertIsNone(frozen.metrics['first_motion_s'])
            else:
                self.assertIsNotNone(frozen.metrics['first_motion_s'])

    def test_each_axis_can_finish_before_the_wrist(self):
        start = [.05, .07, -.09, .11, -.13, 1.]
        combined = Feedback(start).run()['joint_zero_sent_s']
        for j in range(5):
            alone = [0.]*6
            alone[j] = start[j]
            self.assertEqual(combined[j], Feedback(alone).run()['joint_zero_sent_s'][j])
            self.assertLess(combined[j], combined[5])

    def test_j3_diagnostics_and_zero_feedforward_on_real_start(self):
        start = list(map(math.radians, [0., -1.646, 2.294, 15.319, 24.637, 22.776]))
        for lag in (0., .12, .22):
            fake = Feedback(start,lag)
            result = fake.run()
            self.assertLess(result['joint_first_motion_s'][2], .29+lag)
            self.assertLess(result['joint_zero_sent_s'][2]-result['first_group_s'], .45)
            self.assertEqual(result['stage'],'complete')
            self.assertTrue(all(int.from_bytes(data[-2:], 'big') & 4095 == 2047
                                for key,data in fake.sent if 0x15A <= key <= 0x15F))
        frozen = Feedback(start,fault='stalled_j3')
        with self.assertRaisesRegex(RuntimeError, 'J3 未向零位推进，实测 .*2.294°，参考'):
            frozen.run()
        metrics = frozen.metrics
        self.assertEqual(metrics['stalled_joints'],[3])
        self.assertIsNone(metrics['joint_first_motion_s'][2])
        self.assertLess(metrics['elapsed_s'],.50)
        last = metrics['stop_sample']
        self.assertAlmostEqual(last['motors']['J3']['current_a'],-.791)
        self.assertEqual(len(last['mit_frames']),6)
        self.assertEqual(frozen.sent[-1],home.COMMANDS['stop'])
        self.assertEqual(frozen.sent.count(home.COMMANDS['stop']),1)
        # A real movement followed by a static offset is still a failure.
        residual = Feedback(start,fault='j3_residual')
        with self.assertRaisesRegex(RuntimeError, 'J3 未向零位推进'):
            residual.run()
        self.assertIsNotNone(residual.metrics['joint_first_motion_s'][2])
        self.assertEqual(residual.sent[-1], home.COMMANDS['stop'])

    def test_competing_stream_in_stationary_window_cannot_authorize_motion(self):
        fake = Feedback([0.]*6, fault='other')
        with self.assertRaisesRegex(RuntimeError, '0x15A'):
            fake.run()
        self.assertFalse(fake.sent)

    def test_motion_echo_and_competing_stream(self):
        class Echo(Feedback):
            echoed = 0

            def receive(self):
                if len(self.sent) > self.echoed:
                    self.echoed = len(self.sent)
                    return (0x15F, bytes(8)) if self.fault else self.sent[-1]
                return super().receive()
        self.assertEqual(Echo([0.]*6).run()['stage'], 'complete')
        fake = Echo([0.]*6, fault='conflict')
        with self.assertRaisesRegex(RuntimeError, '冲突控制帧'):
            fake.run()
        self.assertEqual(fake.sent[-1], home.COMMANDS['stop'])

    def test_both_sides_recover_with_inward_wire_references(self):
        for q in (home.joint_limits()[0][0]-.01, home.joint_limits()[0][1]+.01):
            fake = Feedback([q, 0., 0., 0., 0., 0.])
            self.assertEqual(fake.run()['initial_outside_joints'], [1])
            angles = [int.from_bytes(data[:2], 'big')*25/65535-12.5
                      for key, data in fake.sent if key == 0x15A]
            self.assertLessEqual(abs(angles[0]), abs(q)+math.radians(.001))
            for a, b in zip(angles, angles[1:]):
                self.assertLessEqual(abs(b), abs(a)+1e-12)

    def test_expired_group_cannot_send_mode_or_axis(self):
        frames = [bytes(8)]*6
        send = Mock()
        with patch('time.monotonic', return_value=1.2), self.assertRaisesRegex(RuntimeError, '组帧超时'):
            home._send_group(frames, None, 1., send, lambda: None)
        send.assert_not_called()
        with patch('time.monotonic', side_effect=[1.]*8 + [1.2]), self.assertRaisesRegex(RuntimeError, '组帧超时'):
            home._send_group(frames, None, 1., send, lambda: None)
        self.assertEqual(send.call_count, 7)

    def test_motor_readings_are_signed_timestamped_diagnostics_only(self):
        state = State()
        with patch('time.monotonic', return_value=1.):
            state.update((0x255, struct.pack('>hhi', -345, 500, -123)))
            state.update((0x2A1, bytes(8)))
        self.assertFalse(state.enabled())
        sample = home._sample(state, .2, 1.25, [0.]*6, [0.]*6)
        self.assertAlmostEqual(sample['motors']['J5']['speed_rad_s'], -.345)
        self.assertAlmostEqual(sample['motors']['J5']['current_a'], .50)
        self.assertAlmostEqual(sample['motors']['J5']['position_rad'], -.123)
        self.assertAlmostEqual(sample['motors']['J5']['age_s'], .25)

    def test_wire_encoding_at_joint_limits_never_points_outside(self):
        for bounds in home.joint_limits():
            for angle in bounds:
                wire = home.mit_payload(angle, 0., bounds=bounds)
                position = int.from_bytes(wire[:2], 'big')*25/65535 - 12.5
                self.assertLessEqual(bounds[0], position)
                self.assertLessEqual(position, bounds[1])
                self.assertLessEqual(abs(position-angle), 25/65535)
            with self.assertRaises(ValueError):
                home.mit_payload(bounds[0]-.00001, 0., bounds=bounds)

    def test_continuous_mit_crossing_panel_limits(self):
        class Drift(Feedback):
            def receive(self):
                frame = super().receive()
                if len(self.sent) >= 13 and frame and frame[0] == 0x2A5 and self.angles:
                    return frame[0], struct.pack('>ii', 0, self.angles.popleft())
                return frame

        for start, readings in [(-3263, [-3365]), (-3400, [-3402]), (-3400, [-3300, -3400])]:
            machine = Drift([0., math.radians(start/1000), 0., 0., 0., 0.])
            machine.angles = deque(readings)
            result = machine.run()
            self.assertFalse(machine.angles)
            self.assertFalse(result['panel_limits_enforced'])
            self.assertEqual(result['stage'], 'complete')
            self.assertNotIn(home.COMMANDS['stop'], machine.sent)

        machine = Drift([0.]*6)
        machine.angles = deque([-6500])
        with self.assertRaisesRegex(RuntimeError, '跟随误差超限'):
            machine.run()
        self.assertEqual(machine.sent[-1], home.COMMANDS['stop'])

    def test_stop_during_home_precedes_disconnection(self):
        b=Backend('fake',discover=False)
        self.addCleanup(b.close)
        b.connected=True
        b.homing_epoch=b.epoch
        transport=b.transport=Mock()
        b.emergency_stop()
        b.select('other')
        transport.send_frame.assert_called_once_with(*home.COMMANDS['stop'])
        self.assertEqual(transport.method_calls[-1][0],'close')

    def test_occupied_port_cannot_start_and_report_is_preserved(self):
        channel=f'offline_{os.getpid()}'
        b=Backend(channel,discover=False)
        self.addCleanup(b.close)
        path=Path('/tmp')/f'piper_can_{os.getuid()}_{channel}.lock'
        self.addCleanup(path.unlink,missing_ok=True)
        with tempfile.TemporaryDirectory() as tmp, patch.object(home,'LOG_DIR',Path(tmp)), path.open('a') as lease:
            fcntl.flock(lease,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with patch.object(b,'prepare') as prepare, self.assertRaisesRegex(RuntimeError,'占用'):
                b.operate('home', b.epoch)
            prepare.assert_not_called()
            report=json.loads(next(Path(tmp).glob('*.json')).read_text())
            self.assertFalse(report['success'])
            self.assertIn('占用',report['error'])
