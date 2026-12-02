import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.aruco import Camera, aruco_dictionary, square_corners, transform_points
from scripts.task.visual_servo.aruco import ArucoSelection, SquareDetector, aruco_settings, camera_target
from scripts.task.visual_servo.aruco_detector import marker_message
from scripts.task.visual_servo.scene import K, marker_texture, render_aruco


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
            transform[:3, 3] = [(index-(len(ids)-1)/2)*.09, 0., .6]
            corners = transform_points(transform, square_corners(.060))
            projected.append((i, transform, self.camera.project(corners)))
        image = render_aruco(projected, textures)
        return SquareDetector(options or self.options).detect(image, self.camera, 1.)

    def test_printed_ids_and_unlisted_id_use_rgb_pnp_at_60_mm(self):
        quads, valid = self.detect([100, 200, 300, 400, 73])
        self.assertEqual(set(valid), {73, 100, 200, 300, 400})
        self.assertEqual(len(quads), 5)
        for board, area, center in valid.values():
            target = camera_target(marker_message(board, area, center))
            self.assertAlmostEqual(target.center[2], .6, delta=.015)
            self.assertGreater(target.direction[2], .95)
            self.assertAlmostEqual(np.linalg.norm(target.corners[1]-target.corners[0]), .060, places=5)

    def test_duplicate_and_unknown_sizes_are_detected_without_pose(self):
        quads, valid = self.detect([100, 100])
        self.assertEqual([i for i, _ in quads], [100, 100])
        self.assertEqual(valid, {})
        options = aruco_settings({'aruco': {'dictionary': self.options[0], 'marker_size_m': None,
                                           'marker_sizes_m': {73: .060}}})
        quads, valid = self.detect([100, 73], options)
        self.assertEqual({i for i, _ in quads}, {73, 100})
        self.assertEqual(set(valid), {73})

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
