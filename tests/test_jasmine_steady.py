"""Offline Steady regressions. No camera, GPU, downloaded backbone or ROS required."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from scripts.tools.jasmine_edge_kit.handoff.observations import load_packet
from scripts.tools.jasmine_edge_kit.steady.history import History
from scripts.tools.jasmine_edge_kit.runtime import run_vision as vision
from scripts.tools.jasmine_edge_kit.steady.pipeline import ColorVotes, Steady, balance
from scripts.tools.jasmine_edge_kit.steady.recovery import Bridge
from scripts.tools.jasmine_edge_kit.verify import STEADY, verify_steady

BUD = [10, 10, 30, 30, 0.90, 0]
IMAGE = np.zeros((720, 1280, 3), dtype=np.uint8)


def prediction(ids, pick, reported=None):
    n = len(ids)
    return dict(
        p=[BUD] * n,
        ids=ids,
        cls=[0] * n,
        sm=[0.86] * n,
        pick=pick,
        reported=list(range(n)) if reported is None else reported,
    )


def replay(*predictions, **options):
    args = SimpleNamespace(point=None, box=None, camera_id="wrist", frame_id="color")
    vars(args).update(options)
    frames = ((IMAGE, "flowers", i, i * 33.0, "video_position_ms") for i in range(len(predictions)))
    rows = list(vision.rows_for_frames(frames, Mock(side_effect=predictions),
                                      None, args, steady_version="steady/test"))
    for row in rows:
        load_packet(json.dumps(row, allow_nan=False))
    return rows


class ObservationsTest(unittest.TestCase):
    def test_single_model_retains_low_score_tracks_and_filters_detections(self):
        args = SimpleNamespace(point=None, box=None, camera_id="wrist", frame_id="color")
        frames = [(IMAGE, "test", i, None, "unavailable") for i in range(2)]
        first = dict(vision.box_record(BUD[:4], 0.9, 0), track_id=3)
        low = dict(first, confidence=0.15)
        infer = Mock(side_effect=[([first], [first]), ([low], [low])])
        rows = list(vision.rows_for_frames(frames, infer, {"report_confidence": 0.25}, args))
        self.assertEqual(rows[1]["detections"], [])
        self.assertEqual(rows[1]["tracker_candidate_count"], 1)
        self.assertEqual(rows[1]["target"]["track_id"], 3)
        self.assertEqual(rows[1]["target"]["status"], "tracked")
        self.assertEqual(rows[0]["model_version"], vision.MODEL_VERSION)
        self.assertNotIn("frame_pick_index", rows[0])

    def test_camera_requests_steady_dimensions_and_releases_capture(self):
        import cv2

        with patch.object(cv2, "VideoCapture") as capture:
            cap = capture.return_value
            cap.read.return_value = True, IMAGE
            frames = vision.capture_frames(None, 2, (1280, 720))
            try:
                _, name, index, _, clock = next(frames)
                self.assertEqual((name, index, clock), ("camera:2", 0, "host_received_unix_ms"))
                cap.set.assert_any_call(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                cap.set.assert_any_call(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            finally:
                frames.close()
            cap.release.assert_called_once()

    def test_pick_changes_without_handing_off_the_lock(self):
        rows = replay(
            prediction([0, 9, 12], 1, [1, 2]), prediction([12], 0), prediction([12, 9], 0)
        )
        self.assertEqual([r["frame_pick_index"] for r in rows], [0, 0, 0])
        self.assertEqual([r["target"]["track_id"] for r in rows], [9, 9, 9])
        self.assertEqual([r["target"]["status"] for r in rows], ["tracked", "lost", "tracked"])
        self.assertIsNone(rows[1]["target"]["box_xyxy"])
        self.assertEqual(rows[2]["detections"][0]["track_id"], 12)

    def test_no_assignment_for_zero_id_or_empty_start(self):
        for first in (prediction([0], 0), prediction([], None)):
            rows = replay(first, prediction([1], 0))
            self.assertTrue(all(r["target"]["status"] == "uninitialized" for r in rows))

    def test_manual_selection_requires_a_single_match(self):
        self.assertEqual(replay(prediction([5], None), box=BUD[:4])[0]["target"]["track_id"], 5)
        row = replay(prediction([5, 6], 0), point=[20, 20])[0]
        self.assertIsNone(row["target"]["track_id"])
        with self.assertRaises(ValueError):
            replay(prediction([1], 0), point=[1280, 0])

    def test_open_flower_has_no_maturity_or_track(self):
        result = prediction([0], None)
        result.update(cls=[2], sm=[None])
        det = replay(result)[0]["detections"][0]
        self.assertEqual(det["class_name"], "flower_opened")
        self.assertIsNone(det["maturity_score"])
        self.assertIsNone(det["track_id"])


class TemporalTest(unittest.TestCase):
    @staticmethod
    def vote(votes, frame, tid=4, pair=(0.80, 0.82), anchor=None):
        result = dict(
            sm=[0.4],
            cls=[1],
            verified=[[p] for p in pair],
            anchors=[anchor],
            quality=[0.9],
        )
        votes.step(frame, [BUD], [tid], result)
        return result["cls"][0]

    def test_same_id_needs_four_supporting_frames_and_can_revert(self):
        votes = ColorVotes()
        self.assertEqual([self.vote(votes, i) for i in range(4)], [1, 1, 1, 0])
        self.assertEqual(self.vote(votes, 4, pair=(0.27, 0.9)), 1)
        self.assertEqual(self.vote(votes, 5), 1)

    def test_no_cross_id_or_stale_votes(self):
        votes = ColorVotes()
        for i in range(3):
            self.vote(votes, i)
        self.assertEqual(self.vote(votes, 3, tid=9), 1)
        self.assertEqual(self.vote(votes, 4), 1)
        for i in range(5, 12):
            self.assertEqual(self.vote(votes, i, anchor=[0.90, 1]), 1)
        for i in range(12, 15):
            self.assertEqual(self.vote(votes, i), 1)

    def test_blue_cast_is_corrected_only_on_relevant_frames(self):
        neutral = np.full((24, 24, 3), 96, dtype=np.uint8)
        self.assertEqual(balance(neutral)[1], 1)
        blue = neutral.copy()
        blue[:, :, 2] = 48
        self.assertGreater(balance(blue)[1], balance(blue, soft=True)[1])
        self.assertGreater(balance(blue, soft=True)[1], 1)

    def test_bridge_cannot_propagate_its_own_prediction(self):
        bridge = Bridge()
        bridge.step([BUD], [])
        self.assertEqual(bridge.step([], [BUD]), [[10, 10, 30, 30, 0.25, 0.0]])
        self.assertFalse(bridge.step([], [BUD]))

    def test_missing_frame_resets_crop_history(self):
        history = History()

        def score(value):
            return lambda boxes: [(value, 0.5, None)] * len(boxes)

        history.step(0, [BUD], [1], [], score(0.99), [1.0])
        history.step(1, [], [], [], score(0.99), [])
        result = history.step(2, [BUD], [1], [], score(0.1), [1.0])
        self.assertEqual(result["cls"], [1])

    def test_wrong_frame_size_fails_before_inference(self):
        engine = Mock()
        with self.assertRaisesRegex(ValueError, "1280"):
            Steady(engine).step(0, np.zeros((480, 640, 3), dtype=np.uint8))
        engine.proposals.assert_not_called()


class ModelTest(unittest.TestCase):
    def test_both_manifests_match_files(self):
        self.assertEqual(verify_steady("B"), verify_steady("D"))

    def test_incomplete_or_corrupt_weights_fail_before_loading(self):
        manifest = json.loads((STEADY / "manifest.json").read_text(encoding="utf8"))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "B").mkdir()
            (root / "B/small.pt").write_bytes(b"wrong model")
            (root / "manifest.json").write_text(json.dumps(manifest))
            with self.assertRaisesRegex(ValueError, "small.pt"):
                verify_steady("B", root)
            del manifest["folds"]["B"]["weights"]["small.pt"]
            (root / "manifest.json").write_text(json.dumps(manifest))
            with self.assertRaisesRegex(ValueError, "清单"):
                verify_steady("B", root)


if __name__ == "__main__":
    unittest.main()
