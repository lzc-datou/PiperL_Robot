"""Offline checks of the five-dimensional secondary task and measured lag."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.visual_servo.roll_relief import RollRelief
from scripts.task.visual_servo.response_report import rate_delay


class RollTests(unittest.TestCase):
    def setUp(self):
        self.config = dict(rate=100., joint_acceleration=1.5, command_timeout=.2,
                           trajectory_horizon=.30, dls_rotation_weight=.25,
                           control=dict(angular_speed=1.5))
        self.jac = np.eye(6)
        self.jac[3, 5] = .3
        self.velocity = np.zeros(6)
        self.velocity[3] = .1
        self.high = np.ones(6)
        self.high[3] = .06
        self.relief = RollRelief()

    def solve(self, rotation=np.eye(3)):
        return self.relief.solve(self.velocity, self.jac, rotation, -np.ones(6), np.ones(6),
                                 np.ones(6), self.high, self.config, .5)

    def test_smooth_relief_preserves_translation_and_normal(self):
        previous = self.velocity.copy()
        for _ in range(25):
            step = self.solve()
            np.testing.assert_allclose((self.jac @ (step-self.velocity))[:5], 0., atol=1e-12)
            self.assertLessEqual(np.max(abs(step-previous)), .00375+1e-12)
            self.assertLess(step[3], self.velocity[3])
            previous = step
        # Positive roll at the configured travel ceiling must not grow.
        end = Rotation.from_euler('z', 15, degrees=True).as_matrix()
        self.assertLessEqual(self.solve(end)[5], 1e-10)

    def test_idle_clearance_and_rank_loss_do_not_inject_motion(self):
        self.velocity[:] = 0.
        np.testing.assert_array_equal(self.solve(), self.velocity)
        self.velocity[3] = .1
        self.jac[1] = self.jac[0]
        np.testing.assert_array_equal(self.solve(), self.velocity)
        self.assertEqual(self.relief.reason, 'rank')
        self.jac = np.eye(6)
        np.testing.assert_array_equal(self.solve(), self.velocity)
        self.high[:] = 1.
        np.testing.assert_array_equal(self.solve(), self.velocity)

    def test_report_keeps_waiting_gaps_and_warning_on_stop(self):
        import json
        from pathlib import Path
        import tempfile
        from scripts.task.visual_servo.response_report import report

        sample = dict(active=True, guard='running', frozen=False, waiting=False, boundary='',
                      guard_epoch=5, joints_rad=[0.]*6, jog_rad_s=[0.]*6, servo_code=0,
                      connector_gap_mm=13., clearance_scale=.5)
        rows = [dict(sample, command_stamp=t, feedback_stamp=t) for t in (1., 1.1, 1.11, 1.12, 2.)]
        rows[1].update(waiting=True)
        rows[3].update(guard='fault', servo_code=4)
        rows[4].update(guard_epoch=6)
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'outputs') as folder:
            path = Path(folder)
            (path/'tracking.jsonl').touch()
            (path/'control_ticks.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            result = report(path)
        self.assertEqual(result['servo_code_ticks']['4'], 1)
        self.assertEqual(result['timing']['waiting_ticks'], 1)
        self.assertAlmostEqual(result['timing']['feedback_stamp_max_gap_ms'], 100.)
        self.assertEqual(result['connector']['limited_ticks'], 3)

    def test_lag_uses_source_time_and_rejects_stationary_axes(self):
        t = np.arange(0., 8., .01)
        v = np.sin(3.*t)+.3*np.sin(16.*t)
        q = np.cumsum(np.r_[np.zeros(8), v[:-8]])*.01
        delay = rate_delay(t, q[:, None], t, v[:, None], 0)
        self.assertAlmostEqual(delay['delay_ms'], 70, delta=5)
        self.assertIsNone(rate_delay(t, q[:, None]*0., t, v[:, None], 0))
