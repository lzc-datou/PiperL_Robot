"""Offline only. Run as a module to print the PD / integral comparison."""
from collections import deque
import json
import math
import unittest
from unittest.mock import patch

from scripts.tools.control_panel import mit_home as home
from tests.test_control_panel_mit_home import Feedback


class Plant(Feedback):
    """Six decoupled synthetic inertias, 1 ms integration, delayed CAN commands."""

    def __init__(self, bias=.20, delay=.02, locked=False, inertia=.018, j3_deg=2.397):
        super().__init__(list(map(math.radians, [0., -3.384, j3_deg, 0., 24.017, 0.])))
        self.bias, self.delay, self.locked, self.inertia = bias, delay, locked, inertia
        self.pending = deque()
        self.command = None
        self.speed = [0.]*6
        self.trace = []
        self.batch = []

    def send(self, key, data):
        self.sent.append((key, data))
        if 0x15A <= key <= 0x15F:
            bits = int.from_bytes(data, 'big')
            j = key-0x15A
            # Nominal SDK zero codes are treated as exact zero in this model.
            def decode(code, full, span):
                return 0. if code == full//2 else (code/full-.5)*span
            self.batch.append((decode(bits >> 48, 65535, 25),
                               decode((bits >> 36) & 4095, 4095, 90),
                               ((bits >> 24) & 4095)*500/4095,
                               ((bits >> 12) & 4095)*10/4095-5,
                               decode(bits & 4095, 4095, 32)*home.TORQUE_C[j]))
            if j == 5:
                self.pending.append((self.t+self.delay, self.batch))
                self.batch = []

    def receive(self):
        while self.pending and self.pending[0][0] <= self.t:
            _, self.command = self.pending.popleft()
        if self.command:
            for j, (p, v, kp, kd, ff) in enumerate(self.command):
                if self.locked and j == 2:
                    continue
                torque = kp*(p-self.q[j])+kd*(v-self.speed[j])+ff
                torque += (self.bias if j == 2 else 0.) - .2*self.speed[j]
                self.speed[j] += torque*.001/self.inertia
                self.q[j] += self.speed[j]*.001
            self.trace.append((self.t, self.q[2], self.command[2][4]))
        return super().receive()

    def simulate(self, enabled):
        with patch('socket.socket', side_effect=AssertionError('offline only')), \
             patch.object(home.time, 'monotonic', lambda: self.t):
            for _ in range(10):
                self.state.update(self.receive())
            try:
                home.run_home(self, self.state, self.send, lambda: None, None, lambda _: None,
                              report=self.metrics, home_mode='trajectory', mit_integral=enabled)
            except RuntimeError as exc:
                self.metrics['error'] = str(exc)
        return dict(integral=enabled, stage=self.metrics['stage'], error=self.metrics.get('error'),
                    elapsed_s=round(self.metrics['elapsed_s'], 3),
                    compensated_deg=round(math.degrees(self.metrics['compensated_rad'][2]), 4)
                    if 'compensated_rad' in self.metrics else None,
                    j3_final_deg=round(math.degrees(self.q[2]), 4),
                    j3_crossing_deg=round(math.degrees(max(0., -min(q for _, q, _ in self.trace))), 4),
                    peak_ff_nm=round(max(abs(t) for _, _, t in self.trace), 5),
                    stop=home.COMMANDS['stop'] in self.sent)


CASES = dict(no_load=dict(bias=0.), light=dict(bias=.05), nominal={}, negative=dict(bias=-.20),
             delay_60ms=dict(delay=.060), delay_120ms=dict(delay=.120), heavy=dict(inertia=.05),
             saturation=dict(bias=.30), overloaded=dict(bias=.50), jam=dict(locked=True),
             jam_near_zero=dict(locked=True, j3_deg=1.161))

class IntegralTests(unittest.TestCase):
    def test_bounded_state_reverses_without_windup(self):
        for sign in (1, -1):
            t = 0.
            for _ in range(500):
                prev = t
                t = home.integral_step(t, -.029*sign, .01, 0.)
                self.assertLessEqual(abs(t-prev), .01*home.I_SLEW+1e-12)
            self.assertEqual(t, sign*home.I_LIMIT)
            self.assertLess(abs(home.integral_step(t, .01*sign, .01, 0.)), abs(t))
            self.assertEqual(home.integral_step(t, 0., .01, 0.), t)
            self.assertEqual(home.integral_step(t, .01, .04, 0.), 0.)
            self.assertLess(abs(home.integral_step(t, .2, .01, .1)), abs(t))
        with self.assertRaises(ValueError):
            home.integral_step(0., math.nan, .01, 0.)

    def test_wire_limit_and_signed_sdk_scaling(self):
        for j, c in enumerate(home.TORQUE_C):
            for t in (-.24, -.20, 0., .20, .24):
                code = int.from_bytes(home.mit_payload(0., 0., axis=j, torque_nm=t), 'big') & 4095
                decoded = (code/4095-.5)*32*c
                self.assertLessEqual(abs(decoded), home.I_LIMIT)
                self.assertLessEqual(abs(decoded-t), 32*c/4095)
        with self.assertRaises(ValueError):
            home.mit_payload(0., 0., torque_nm=.241)

    def test_sdk_parity(self):
        import importlib.util
        if importlib.util.find_spec('pyAgxArm') is None:
            self.skipTest('SDK parity requires project Python')
        from pyAgxArm import PiperFW
        from scripts.task.common.piper_l import create_piper_l
        from unittest.mock import Mock
        with patch('socket.socket', side_effect=AssertionError('offline only')):
            arm = create_piper_l(firmware_profile=PiperFW.V189, channel='mock')
            arm.get_context().comm = Mock()
            for j in range(6):
                for t in (-.20, .20):
                    arm.move_mit(j+1, 0., 0., home.KP, home.KD, t)
                    frame = arm.get_context().comm.send.call_args.args[0]
                    self.assertEqual(bytes(frame.data), home.mit_payload(0., 0., axis=j, torque_nm=t))

    def test_faults_and_offset(self):
        self.assertEqual(Plant().simulate(False)['stage'], 'stalled')
        for name in ('nominal', 'negative', 'heavy', 'delay_60ms', 'delay_120ms', 'saturation'):
            with self.subTest(name=name):
                sim = Plant(**CASES[name])
                result = sim.simulate(True)
                self.assertLess(abs(result['compensated_deg']), .5 if name == 'saturation' else .06)
                self.assertLessEqual(result['peak_ff_nm'], home.I_LIMIT)
                self.assertTrue(result['stop'])
                self.assertGreater(abs(result['j3_final_deg']), .5)
                self.assertIn('撤除积分', result['error'])
        for name in ('jam', 'overloaded', 'jam_near_zero'):
            result = Plant(**CASES[name]).simulate(True)
            if name == 'jam_near_zero':
                self.assertGreater(result['peak_ff_nm'], 0.)
            self.assertTrue(result['stop'])
            self.assertEqual(result['stage'], 'stalled')

    def test_zero_torque_before_success(self):
        for name in ('no_load', 'light'):
            sim = Plant(**CASES[name])
            result = sim.simulate(True)
            self.assertEqual(result['stage'], 'complete')
            self.assertFalse(result['stop'])
            self.assertLess(abs(result['j3_final_deg']), .5)
            log = sim.metrics
            if name == 'light':
                self.assertGreater(result['peak_ff_nm'], 0.)
            if result['peak_ff_nm']:
                self.assertGreaterEqual(log['settled_s']-log['zero_torque_sent_s'], .3)
            self.assertEqual(log['last_integral_nm'], [0.]*6)
            self.assertTrue(all((int.from_bytes(data, 'big') & 4095) == 2047
                                for _, data in sim.sent[-6:]))

    def test_backend_opt_in_and_isolation(self):
        from scripts.tools.control_panel import backend
        for mode in ('movej', 'mit'):
            with self.assertRaises(ValueError):
                backend.Backend(home_mode=mode, mit_integral=True, discover=False)
        for enabled in (False, True):
            panel = backend.Backend(home_mode='trajectory', mit_integral=enabled, discover=False)
            try:
                with patch.object(backend, 'CanFeedback'), patch.object(backend, 'prepare_motion'), \
                     patch.object(backend, 'run_home') as run:
                    panel.prepare('mock', panel.epoch, enable=False, report_data={})
                    self.assertIs(run.call_args.kwargs['mit_integral'], enabled)
            finally:
                panel.close()


if __name__ == '__main__':
    print(json.dumps({name: [Plant(**kw).simulate(enabled) for enabled in (False, True)]
                      for name, kw in CASES.items()}, ensure_ascii=False, indent=2))
