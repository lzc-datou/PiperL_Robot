"""Run with bash scripts/piperl/run.sh python -m unittest discover -s tests -p test_d405_depth_regressions.py."""
from threading import RLock
import time
import tkinter as tk
import unittest
from collections import Counter, deque
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import cv2
import numpy as np

from scripts.tools.d405_depth_accuracy import geometry as g
from scripts.tools.d405_depth_accuracy.observer import Observer
from scripts.tools.d405_depth_accuracy.window import LiveWindow


class DepthRegressions(unittest.TestCase):
    def test_gap_releases_head_but_open_bracket_waits(self):
        img = NS(header=NS(stamp=NS(sec=1, nanosec=0)))
        node = NS(pending=deque([(img, time.monotonic())]), depth_frames=[], used_depth=[],
                  cfg={'max_rgb_depth_skew_ms': 12, 'input_wait_ms': 160},
                  _lock=RLock(), _pending_streams=[], pose_status=None, _pose_at_locked=Mock(return_value=(None, None)), models={}, history_group=None,
                  history=g.DepthHistory(), report=NS(started_at=None), depth_status_counts=Counter(),
                  measure=Mock(return_value=NS(estimates={'depth': g.Estimate('pose_gap')})))
        self.assertIsNone(Observer.next_frame(node))
        node._pose_at_locked.return_value = (None, 85)
        self.assertIsNotNone(Observer.next_frame(node))
        self.assertFalse(node.pending)
        node.measure.assert_called_once_with(img, None, None, 85, {}, None)

    def test_temporal_agreement_excludes_background(self):
        camera = NS(width=100, height=100, k=np.eye(3), d=np.zeros(5))
        pixels = np.array([[6., 12], [12, 6], [91, 85], [85, 91]])
        grid = g.depth_grid_rays(cv2, camera, 1).reshape(100, 100, 3)
        inside = g.inside_quad(grid[:, :, :2].reshape(-1, 2), pixels).reshape(100, 100)
        settings = dict(pixel_stride=1, min_mm=70, max_mm=500, temporal_frames=3)
        for method in ('local', 'local_plane'):
            for second_target, second_bg, expected_frames in ((200, 400, 2), (230, 300, 1)):
                history = g.DepthHistory()
                for stamp, target, bg in ((1, 200, 300), (2, second_target, second_bg)):
                    raw = np.where(inside, target, bg)
                    result = g.estimate_image(cv2, pixels, camera, camera, raw, .001,
                                              np.eye(4), grid, settings, None, method,
                                              history, stamp, np.eye(4))
                self.assertEqual(result.metrics['depth_source_frames'], expected_frames)

    def test_noisy_inner_neighbourhood_retries_outer(self):
        uv = np.array([[1, 1], [1, 2], [2, 1], [2, 2], [3, 3], [4, 4]])
        z = np.array([.15, .15, .2, .2, .25, .25])
        self.assertEqual(g.local_plane_z(uv, z, 10, .07, .5), (None, 'local_depth_spread'))
        outer = [(i, j) for i in range(1, 9) for j in (6, 7, 8)]
        depth, status = g.local_plane_z(np.vstack((uv, outer)), np.r_[z, np.full(len(outer), .2)],
                                        10, .07, .5)
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(depth, .2)

    def test_window_first_frame_label_and_external_close(self):
        win = object.__new__(LiveWindow)
        win.view = Mock()
        win.view.winfo_width.return_value = win.view.winfo_height.return_value = 1
        win.picture, win.caption, win.root = Mock(), Mock(), Mock()
        win.redraw_at, win.image, win.last_caption = 0, None, None
        win.marker_id = 582
        msg = NS(encoding='rgb8', height=720, width=1280, step=3840,
                 is_bigendian=False, data=bytes(720*3840))
        estimate = g.Estimate('ok', metrics={'depth_valid_corners': 4})
        frame = NS(pixels=None, estimates=dict(depth=estimate, pnp=estimate))
        report = NS(metadata={'config': {'depth': {'method': 'local_plane'}}}, started_at=None)
        with patch('scripts.tools.d405_depth_accuracy.window.tk.PhotoImage') as photo:
            win.draw(msg, frame, report)
            self.assertTrue(photo.call_args.kwargs['data'].startswith(b'P6\n1280 720\n'))
        win.status(report, frame, '')
        self.assertIn('局部平面外推', win.last_caption)
        self.assertIn('绿：邻域有效', win.last_caption)
        win.root.update.side_effect = tk.TclError('destroyed')
        self.assertEqual(win.poll(), 'q')
        win.root.destroy.side_effect = tk.TclError('destroyed')
        win.close()
