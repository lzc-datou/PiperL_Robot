import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.aruco import Board, Camera, aruco_dictionary, square_corners, transform_points
from scripts.task.visual_servo.aruco import ArucoSelection, SquareDetector, aruco_settings, camera_target, refine_square_normal
from scripts.task.visual_servo.aruco_detector import marker_message
from scripts.task.visual_servo.scene import K, marker_texture, render_aruco, render_depth


class ArucoVisualServoTests(unittest.TestCase):
    def setUp(self):
        self.options = aruco_settings({}, sim=True)
        self.camera = Camera(640, 480, K, np.zeros(5))

    def detect(self, ids, options=None):
        dictionary = aruco_dictionary(self.options[0])
        textures = {i: marker_texture(dictionary, i) for i in ids}
        projected = []
        for index, i in enumerate(ids):
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler('xy', [176, 4], degrees=True).as_matrix()
            transform[:3, 3] = [(index-(len(ids)-1)/2)*.065, 0., .45]
            corners = transform_points(transform, square_corners(.060))
            projected.append((i, transform, self.camera.project(corners)))
        image = render_aruco(projected, textures)
        depth = render_depth([(pose, px) for _, pose, px in projected])
        return SquareDetector(options or self.options).detect(image, self.camera, 1., depth, self.camera, np.eye(4))

    def test_refined_normal_preserves_depth_translation_and_rejects_wrong_size(self):
        rotation = Rotation.from_euler('x', 144, degrees=True).as_matrix()
        center = np.array([.01, 0., .32])
        corners = square_corners(.06) @ rotation.T + center
        pixels = self.camera.project(corners)
        noisy = Rotation.from_euler('x', 154, degrees=True).as_matrix()[:, 2]
        board = Board(400, 1., center, noisy, corners)
        refined = refine_square_normal(board, pixels, self.camera, .06)
        np.testing.assert_allclose(refined.normal, rotation[:, 2], atol=1e-6)
        np.testing.assert_array_equal(refined.center, center)
        self.assertIs(board, refine_square_normal(board, pixels, self.camera, .12))

    def test_printed_ids_and_unlisted_id_use_rgbd_at_60_mm(self):
        quads, valid = self.detect([100, 200, 300, 400, 73])
        self.assertEqual(set(valid), {73, 100, 200, 300, 400})
        self.assertEqual(len(quads), 5)
        for board, area, center in valid.values():
            target = camera_target(marker_message(board, area, center))
            self.assertAlmostEqual(target.center[2], .45, delta=.015)
            self.assertGreater(target.direction[2], .95)
            self.assertAlmostEqual(np.linalg.norm(target.corners[1]-target.corners[0]), .060, delta=.006)

    def test_duplicate_is_rejected_and_depth_works_without_known_size(self):
        quads, valid = self.detect([100, 100])
        self.assertEqual([i for i, _ in quads], [100, 100])
        self.assertEqual(valid, {})
        options = aruco_settings({'aruco': {'dictionary': self.options[0], 'marker_size_m': None,
                                           'marker_sizes_m': {73: .060}}})
        quads, valid = self.detect([100, 73], options)
        self.assertEqual({i for i, _ in quads}, {73, 100})
        self.assertEqual(set(valid), {73, 100})

    def test_automatic_lock_uses_three_fresh_frames_and_never_switches(self):
        _, detected = self.detect([73, 100, 200])
        markers = {i: marker_message(*value) for i, value in detected.items()}
        s = ArucoSelection(.15)
        self.assertIsNone(s.choose(markers, 1.))
        self.assertIsNone(s.choose(markers, 1.03))
        self.assertIsNone(s.choose(markers, 1.30))  # Break in the confirmation sequence.
        self.assertIsNone(s.choose(markers, 1.33))
        lock = s.choose(markers, 1.36).id
        self.assertIsNone(s.choose({i: m for i, m in markers.items() if i != lock}, 1.39))
        self.assertEqual(s.locked, lock)
        self.assertEqual(s.choose(markers, 1.42).id, lock)

    def test_metrics_recover_known_delay_and_reject_still_trials(self):
        from scripts.task.visual_servo.tracking_metrics import measure
        times = np.arange(0., 6., .02)
        samples = [dict(event='tracking_sample', generation=1, target_id=100, stamp=t,
                        target_m=[.030*np.sin(4*t), 0., 0.],
                        tcp_m=[.030*np.sin(4*(t-.12)), 0., 0.]) for t in times]
        report, = measure(samples)
        self.assertAlmostEqual(report['lag_ms'], 120., places=5)
        self.assertLess(report['worst_reversal_overshoot_mm'], .05)
        for row in samples:
            row['target_m'] = [0., 0., 0.]
        self.assertEqual(measure(samples), [])

    def test_trial_summary_recovers_joint_feedback_delay_and_counts_limited_ticks(self):
        from scripts.task.visual_servo.tracking_metrics import trial_summary
        ticks = []
        for t in np.arange(0., 5., .01):
            pos = -.1*np.cos(3*(t-.12))/3
            ticks.append(dict(command_stamp=t+.002, feedback_stamp=t+.002, generation=1, active=True,
                              guard='running', frozen=False, joints_rad=[pos]*6,
                              jog_rad_s=[.1*np.sin(3*t)]*6, speed_scale=.3,
                              desired_twist=[.1]*6, limited_twist=[.08]*3+[.1]*3))
        summary = trial_summary([], ticks)
        self.assertEqual(summary['pbvs_ticks'], len(ticks))
        self.assertEqual(summary['linear_slew_limited_fraction'], 1.)
        self.assertEqual(summary['angular_slew_limited_fraction'], 0.)
        self.assertEqual(len(summary['joint_velocity_response']), 6)
        for axis in summary['joint_velocity_response']:
            self.assertAlmostEqual(axis['lag_ms'], 120., delta=11.)
            self.assertGreater(axis['correlation'], .99)

    def test_center_only_depth_keeps_rgb_footprint_without_a_normal(self):
        from scripts.task.common.board_depth import CenterObservation
        center = CenterObservation(400, 1., np.array([0., 0., .2]))
        uv = np.array([[280., 210.], [360., 210.], [360., 270.], [280., 270.]])
        target = camera_target(marker_message(center, 4800., 0., corner_rays=self.camera.rays(uv)))
        self.assertIsNone(target.direction)
        np.testing.assert_allclose(self.camera.project(target.corners), uv)

    def test_fixed_target_waits_for_requested_id_and_survives_session_reset(self):
        _, detected = self.detect([73, 100])
        markers = {i: marker_message(*value) for i, value in detected.items()}
        s = ArucoSelection(.15)
        s.requested = 73
        for stamp in (1., 1.04, 1.08, 1.12):
            self.assertIsNone(s.choose({100: markers[100]}, stamp))
        for stamp in (1.16, 1.20):
            self.assertIsNone(s.choose(markers, stamp))
        self.assertEqual(s.choose(markers, 1.24).id, 73)
        s.reset()
        self.assertIsNone(s.locked)
        self.assertEqual(s.requested, 73)
