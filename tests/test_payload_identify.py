"""Offline identification checks with synthetic link loads and fixed sensor offsets."""

import math
import unittest

import numpy as np

from scripts.tools.payload_identification.identify import estimate, groups
from scripts.tools.payload_identification.model import current_scales, geometry, joint_limits


MASS = 0.218
CENTER = np.array([0.012, -0.031, 0.080])
BIAS = np.array([0.15, -0.17, 0.21, 0.06, -0.09, 0.11])
# Synthetic angles for checking observability only. These are not motion targets.
POSES = np.deg2rad(
    np.random.default_rng(3811).uniform(
        [-100, 5, -150, -105, -80, -148], [100, 160, -5, 105, 80, 148], (16, 6)
    )
)


def observations(
    poses=POSES, *, mass=MASS, center=CENTER, bias=0.0, source='loaded', mode=6, down=(0.0, 0.0, -1.0)
):
    """Sum the moments of all distal forces without calling the estimator's regressor."""
    g = 9.81 * np.asarray(down) / np.linalg.norm(down)
    rows = []
    for n, q in enumerate(poses):
        axes, origins, links, flange, rotation = geometry(q)
        links.append((mass, flange + rotation @ center))
        hold = []
        for i, (axis, origin) in enumerate(zip(axes, origins)):
            moment = sum(np.cross(point - origin, m * g) for m, point in links[i:])
            hold.append(-axis @ moment)
        amps = np.array(hold) / current_scales() + bias
        rows.append(
            dict(q=q.tolist(), current=amps.tolist(), mode=mode, source=source, start_s=n * 3.0)
        )
    return rows


class PayloadIdentificationTests(unittest.TestCase):
    def assert_exact(self, info):
        self.assertEqual(info['reasons'], [])
        self.assertEqual(info['rank'], 4)
        result = info['result']
        self.assertAlmostEqual(result['mass_kg'], MASS, places=10)
        np.testing.assert_allclose(result['first_moment_kg_m'], MASS * CENTER, atol=1e-10)
        np.testing.assert_allclose(result['com_link6_m'], CENTER, atol=1e-10)
        np.testing.assert_allclose(info['cv_mass_range_kg'], MASS, atol=1e-10)
        self.assertLess(info['cv_current_ratio'], 1e-10)

    def test_exact_recovery_on_level_and_tilted_bases(self):
        for down in ((0.0, 0.0, -1.0), (0.3, -0.8, -0.2)):
            with self.subTest(down=down):
                info = estimate(observations(down=down), down=down)
                self.assertEqual(info['poses'], 16)
                self.assertFalse(info['paired'])
                self.assert_exact(info)

    def test_unloaded_reference_removes_offsets_despite_pose_mismatch_and_shuffle(self):
        loaded = observations(bias=BIAS)
        # Biases are constant in amperes. The bare-arm torque itself changes with q.
        empty_q = POSES + np.deg2rad([0.1, -0.22, 0.2, 0.3, 0.11, -0.4])
        empty = observations(empty_q, mass=0.0, bias=BIAS, source='empty')
        self.assertIsNone(estimate(loaded)['result'])
        info = estimate(loaded, reference=empty[::-1])
        self.assertTrue(info['paired'])
        self.assertEqual(info['unmatched'], 0)
        self.assert_exact(info)

    def test_mode_filter_and_both_sides_of_each_joint_limit(self):
        lower, upper = joint_limits()
        extras = []
        for i in range(6):
            for edge in (lower[i] + math.radians(1), upper[i] - math.radians(1)):
                pose = POSES[0].copy()
                pose[i] = edge
                extras.append(pose)
        rows = observations() + observations(extras) + observations(mode=1)
        mit = estimate(rows)
        self.assertEqual((mit['samples'], mit['near_limit']), (28, 12))
        self.assert_exact(mit)
        movej = estimate(rows, mode=1)
        self.assertEqual((movej['samples'], movej['near_limit']), (16, 0))
        self.assert_exact(movej)
        with self.assertRaises(ValueError):
            estimate(rows, mode=5)

    def test_repeated_pose_has_one_vote_even_after_many_visits(self):
        rows = observations()
        info = estimate(rows + rows[:1] * 50)
        self.assertEqual((info['poses'], info['repeated']), (16, 50))
        self.assert_exact(info)
        rejected = estimate(rows[:11] * 3)
        self.assertEqual(rejected['poses'], 11)
        self.assertIsNone(rejected['result'])
        self.assertIn('独立姿态', ''.join(rejected['reasons']))

    def test_base_yaw_alone_cannot_add_gravity_excitation_when_level(self):
        poses = np.tile(POSES[0], (16, 1))
        poses[:, 0] = np.linspace(-1.5, 1.5, 16)
        rows = observations(poses)
        info = estimate(rows)
        self.assertEqual((info['poses'], info['repeated']), (1, 15))
        self.assertLess(info['rank'], 4)
        self.assertIn('不满秩', ''.join(info['reasons']))
        self.assertIsNone(info['candidate'])
        self.assertIsNone(info['result'])
        self.assertEqual(len(groups(rows, down=[1.0, 0.0, 0.0])), 16)

    def test_near_repeat_chain_stays_in_one_validation_fold(self):
        poses = np.tile(POSES[0], (3, 1))
        poses[:, 4] += np.deg2rad([0.0, 2.0, 4.0])
        self.assertEqual(groups(observations(poses)), [[0, 1, 2]])

    def test_one_contaminated_pose_fails_held_out_prediction(self):
        rows = observations()
        rows[1]['current'][2] += 0.5
        info = estimate(rows)
        self.assertIsNotNone(info['candidate'])
        self.assertIsNone(info['result'])
        self.assertIn('电流均方根误差', ''.join(info['reasons']))
        self.assertGreater(info['cv_rmse_nm'][2] / current_scales()[2], 0.08)

    def test_repeat_disagreement_fails_even_with_a_correct_median(self):
        rows = observations()
        repeat = observations(POSES[:1], source='repeat')[0]
        repeat['current'][4] -= 0.18
        info = estimate(rows + [rows[0], repeat])
        self.assertEqual(info['repeated'], 2)
        self.assertAlmostEqual(info['candidate']['mass_kg'], MASS)
        self.assertIsNone(info['result'])
        self.assertIn('残差电流跨度', ''.join(info['reasons']))

    def test_reference_requires_same_mode_and_all_six_coordinates(self):
        loaded = observations()
        shifted = POSES.copy()
        shifted[:, 0] += math.radians(0.6)  # Yaw still matters for matching.
        for reference in (
            observations(shifted, mass=0.0, source='empty'),
            observations(mode=1, mass=0.0, source='empty'),
            observations(mass=0.0, source='loaded'),
            [],
        ):
            with self.subTest(reference_size=len(reference)):
                info = estimate(loaded, reference=reference)
                self.assertIsNone(info['result'])
                self.assertEqual((info['unmatched'], info['poses']), (16, 0))

    def test_reference_cannot_be_reused_for_repeated_holds(self):
        loaded = observations()
        reference = observations(mass=0.0, source='empty')
        info = estimate(loaded + loaded[:2], reference=reference)
        self.assertEqual((info['unmatched'], info['poses'], info['repeated']), (2, 16, 0))
        self.assert_exact(info)

    def test_matching_prioritizes_number_of_pairs_over_nearest_neighbor(self):
        poses = np.tile(POSES[0], (2, 1))
        poses[:, 0] = np.deg2rad([0.0, 0.4])
        reference = poses.copy()
        reference[:, 0] = np.deg2rad([0.2, -0.45])
        # Taking the closest match for the first row would strand row two.
        info = estimate(
            observations(poses), reference=observations(reference, mass=0.0, source='empty')
        )
        self.assertEqual((info['unmatched'], info['poses'], info['repeated']), (0, 1, 1))

    def test_rejects_nonphysical_mass_or_center_outside_check_range(self):
        for rows in (observations(mass=-0.1), observations(center=np.array([0.26, 0.0, 0.0]))):
            info = estimate(rows)
            self.assertIsNone(info['result'])
            self.assertIn('质量非正或质心', ''.join(info['reasons']))
