"""Offline PiPER-L hold selection and gravity checks with synthetic telemetry."""

import math
import unittest

import numpy as np

from scripts.tools.payload_identification.model import current_scales, geometry, gravity, regressor
from scripts.tools.payload_identification.stationary import Stationary


# Recorded joint angles at the start of 2026-12-12 17:37 homing, in radians.
NEAR_ZERO = np.deg2rad([0.0, -1.646, 2.294, 15.319, 24.637, 22.776])
TILTED = np.deg2rad([30.0, 60.0, -40.0, 30.0, -22.0, 106.0])
CURRENT = [-0.07, 0.90, -0.96, -0.09, -0.68, -0.01]


def row(i, *, hz=100, mode=6, q=NEAR_ZERO, current=CURRENT):
    return dict(
        t=i / hz, q=list(q), current=list(current), speed=[0.0] * 6, mode=mode, valid=True, reason=''
    )


def feed(detector, samples):
    return [pose for sample in samples if (pose := detector.update(sample)) is not None]


class StationaryTests(unittest.TestCase):
    def test_waits_for_full_window_and_skips_initial_current_transient(self):
        for mode in (1, 6):
            detector = Stationary()
            before = [row(i, mode=mode, current=[1.5] * 6 if i < 35 else CURRENT) for i in range(120)]
            self.assertFalse(feed(detector, before))
            pose = detector.update(row(120, mode=mode))
            self.assertEqual((pose['start_s'], pose['end_s'], pose['count']), (0.35, 1.2, 86))
            self.assertEqual(pose['mode'], mode)
            np.testing.assert_allclose(pose['q'], NEAR_ZERO)
            self.assertEqual(pose['current'], CURRENT)
            self.assertEqual(pose['speed_p95'], [0.0] * 6)
            self.assertEqual(pose['current_span'], [0.0] * 6)

    def test_same_pose_only_once_until_a_new_hold(self):
        detector = Stationary()
        self.assertEqual(len(feed(detector, (row(i) for i in range(300)))), 1)
        near = NEAR_ZERO.copy()
        near[3] += math.radians(1.0)
        self.assertFalse(feed(detector, (row(i, q=near) for i in range(300, 470))))
        poses = feed(detector, (row(i, q=TILTED) for i in range(470, 650)))
        self.assertEqual(len(poses), 1)
        np.testing.assert_allclose(poses[0]['q'], TILTED)

    def test_partial_holds_cannot_bridge_time_mode_drive_or_speed_faults(self):
        for name, event, resume in (
            ('duplicate', row(79), 81),
            ('out-of-order', row(77), 81),
            ('gap', row(86), 87),
            ('nonfinite clock', dict(row(80), t=float('nan')), 81),
            ('motion mode change', row(80, mode=1), 81),
            ('CPV', row(80, mode=5), 81),
            ('drive fault', dict(valid=False, reason='J3 未使能', q=[], speed=[], current=[]), 81),
            ('speed spike', dict(row(80), speed=[0.0, 0.0, -0.18, 0.0, 0.0, 0.0]), 81),
        ):
            with self.subTest(name=name):
                detector = Stationary()
                self.assertFalse(feed(detector, (row(i) for i in range(80))))
                self.assertIsNone(detector.update(event))
                self.assertFalse(feed(detector, (row(i) for i in range(resume, resume + 90))))
                self.assertEqual(
                    len(feed(detector, (row(i) for i in range(resume + 90, resume + 140)))), 1
                )

    def test_rejects_unstable_or_sparse_data(self):
        for cause in (
            '关节角未稳定',
            '电流未稳定',
            '电机速度未稳定',
            '未观察到有效保持电流',
            '反馈频率不足',
        ):
            with self.subTest(cause=cause):
                hz = 50 if cause == '反馈频率不足' else 100
                observations = [row(i, hz=hz) for i in range(int(1.2 * hz) + 1)]
                for i, sample in enumerate(observations):
                    if cause == '关节角未稳定' and i == 10:
                        sample['q'][0] += math.radians(0.2)
                    elif cause == '电流未稳定' and i % 3 == 0:
                        sample['current'][1] += 0.2
                    elif cause == '电机速度未稳定' and i % 3 == 0:
                        sample['speed'][4] = -0.06
                    elif cause == '未观察到有效保持电流':
                        sample['current'] = [0.01] * 6
                detector = Stationary()
                self.assertFalse(feed(detector, observations))
                self.assertEqual(detector.status, cause)

    def test_single_current_outlier_does_not_bias_median(self):
        samples = [row(i) for i in range(121)]
        samples[65]['current'][2] = -3.0
        (pose,) = feed(Stationary(), samples)
        self.assertEqual(pose['current'], CURRENT)
        self.assertEqual(pose['current_span'][2], 0.0)

    def test_nonfinite_or_missing_axis_is_never_a_measurement(self):
        for field, contents in [('q', [0.0] * 5), ('speed', [np.nan] * 6), ('current', [np.inf] * 6)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                Stationary().update(dict(row(1), **{field: contents}))


class GravityTests(unittest.TestCase):
    def test_known_flange_and_bare_arm_values(self):
        # Reference values from independent URDF Rz Ry Rx frame composition
        # and finite differences of the sum of link mass * height * 9.81.
        for q, position, expected in (
            (
                np.zeros(6),
                [0.073061067, 0.0, 0.227594919],
                [0.0, 3.46703137, -3.69054602, -0.01147410, -0.24688706, 0.0],
            ),
            (
                NEAR_ZERO,
                [0.067039429, 0.010022153, 0.176219767],
                [0.0, 3.49788052, -3.68199294, 0.01655285, -0.22411127, 0.00013007],
            ),
            (
                TILTED,
                [0.248419464, 0.123743644, 0.382000968],
                [0.0, -0.85729064, -3.67481513, -0.05376667, -0.21622340, 0.00015463],
            ),
        ):
            with self.subTest(q=q.tolist()):
                axes, _, bodies, flange, rotation = geometry(q)
                self.assertEqual(len(bodies), 6)
                np.testing.assert_allclose(np.linalg.norm(axes, axis=1), 1.0, atol=1e-10)
                np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-10)
                self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
                np.testing.assert_allclose(flange, position, atol=1e-7)
                bare, design = regressor(q)
                self.assertEqual(design.shape, (6, 4))
                np.testing.assert_allclose(bare, expected, atol=1e-6)
                np.testing.assert_allclose(design[0], 0.0, atol=1e-10)

    def test_loaded_torque_equals_gradient_of_potential_for_rotated_bases(self):
        mass = 0.217
        offset = np.array([0.014, -0.052, 0.073])  # link6 coordinates, metres
        params = np.r_[mass, mass * offset]
        for q, down in ((NEAR_ZERO, [0, 0, -1]), (TILTED, [0.3, -0.8, -0.2])):
            with self.subTest(down=down):
                g = 9.81 * np.asarray(down) / np.linalg.norm(down)

                def potential(joints):
                    _, _, bodies, flange, rotation = geometry(joints)
                    payload_position = flange + rotation @ offset
                    return -sum(m * (g @ p) for m, p in bodies) - mass * (g @ payload_position)

                h = 1e-6
                numerical = [
                    (potential(q + step) - potential(q - step)) / (2 * h) for step in np.eye(6) * h
                ]
                bare, design = regressor(q, down)
                np.testing.assert_allclose(bare + design @ params, numerical, rtol=1e-6, atol=1e-7)

    def test_gravity_normalization_reversal_and_invalid_inputs(self):
        np.testing.assert_allclose(gravity([0, 0, -5]), [0.0, 0.0, -9.81])
        for a, b in zip(regressor(TILTED, [0, -1, 0]), regressor(TILTED, [0, 3, 0])):
            np.testing.assert_allclose(a, -b, atol=1e-10)
        for bad in ([0.0, 0.0, 0.0], [1.0, 2.0], [0.0, 0.0, np.nan], [0.0, 1.0, np.inf]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                regressor(TILTED, bad)
        with self.assertRaises(ValueError):
            geometry([0.0] * 7)

    def test_current_scaling_is_piper_l_specific_and_immutable(self):
        scales = current_scales()
        np.testing.assert_allclose(scales, [4.725, 4.134375, 4.725] + [0.9576 * 0.813252] * 3)
        self.assertFalse(scales.flags.writeable)
