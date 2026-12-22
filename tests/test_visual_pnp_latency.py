"""Offline checks for the real MoveJ image path. No camera, DDS or motor IO."""
import json
from threading import Event
from unittest.mock import Mock

import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo

from scripts.task.visual_servo.aruco import SquareDetector, short_exposure
from scripts.task.visual_servo.aruco_detector import RGBDProcessor
from scripts.task.visual_servo.pnp_workers import DiagnosticWriter, PreviewWorker
from tests.test_visual_pnp import CAM, CONFIG, OPTIONS, ColorRenderer, render, settings, square


@pytest.fixture
def detector():
    instance = SquareDetector(OPTIONS, fit_edges=True, pnp_solver='ippe_lm',
                              verify_clutter=True, predict_roi=True)
    yield instance
    instance.close()


@pytest.mark.parametrize('other', [0, 300])
def test_full_field_conflict_outside_crop(detector, other):
    renderer = ColorRenderer(CAM)
    left = square((-.062, 0., .22), key=300)
    first = render(renderer, left)
    assert 300 in detector.detect(first, CAM, 1., locked=300)[1]
    assert 300 in detector.detect(first, CAM, 1.033, locked=300)[1]
    assert detector.diagnostics['search'] == 'roi'
    gray = render(renderer, left, square((.065, .016, .24), key=other))
    hits, valid = detector.detect(gray, CAM, 1.066, locked=300)
    assert len(hits) == 2 and not valid
    assert detector.diagnostics['reason'] == 'multiple_ids'
    assert detector.pnp.previous is None and detector.last_image is None


def test_prediction_is_search_only_and_falls_back_same_exposure(detector):
    renderer = ColorRenderer(CAM)
    left = render(renderer, square((-.062, 0., .22), key=300))
    right = render(renderer, square((.065, .016, .24), key=300))
    detector.detect(left, CAM, 1., locked=300)
    assert detector._roi(left, CAM, 1.033, 0) is None
    assert detector._roi(left, CAM, 1.133, 300) is None
    board = detector.detect(right, CAM, 1.033, locked=300)[1][300][0]
    assert board.center[0] > .060 and detector.diagnostics['roi_fallback']
    assert 'native' in detector.diagnostics['stages_ms']
    assert not detector.detect(np.zeros_like(right), CAM, 1.066, locked=300)[1]
    assert detector.diagnostics['reason'] == 'no_id'
    detector.detect(right, CAM, 1.099, locked=300)
    detector.detect(right, CAM, 1.132, locked=300, allow_roi=False)
    assert 'roi' not in detector.diagnostics
    detector.reset()
    assert detector.older_pixels is None and detector.last_image is None
    assert short_exposure(2000) and short_exposure(8000)
    assert not any(map(short_exposure, (31979, None, -1, float('nan'), True)))


def test_preview_keeps_only_latest_and_drains_on_close():
    entered, release = Event(), Event()
    seen = []

    def render_one(value, wait, lost):
        seen.append((value, lost))
        entered.set()
        release.wait(2.)

    worker = PreviewWorker(render_one, Mock())
    try:
        worker.submit(1)
        assert entered.wait(2.)
        worker.submit(2)
        worker.submit(3)
    finally:
        release.set()
        worker.close()
    assert seen == [(1, 0), (3, 1)]
    assert worker.published == 2 and not worker.failed


def test_slow_overlay_does_not_block_pose_or_mix_exposures(tmp_path):
    cfg = settings(CONFIG/'movej_real.yaml')
    node = Mock()
    node.create_publisher.side_effect = lambda *a: Mock()
    node.frame_metadata = dict(actual_exposure=2000)
    display = Mock()
    display.get_subscription_count.return_value = 1
    sensor = RGBDProcessor(node, cfg, chess=False, sim=False, display=display)
    sensor.preview.get_subscription_count.return_value = 1
    info = CameraInfo(width=640, height=480, distortion_model='plumb_bob',
                      k=CAM.matrix.ravel().tolist(), d=CAM.distortion.tolist())
    info.header.frame_id = cfg['frame']
    gray = render(ColorRenderer(CAM), square(key=300))
    entered, release = Event(), Event()
    original = sensor.draw_preview
    writer = sensor.diagnostic_log = DiagnosticWriter(tmp_path)

    def blocked(*args):
        entered.set()
        release.wait(2.)
        original(*args)

    sensor.draw_preview = blocked

    def process(image, stamp):
        node.get_clock().now().nanoseconds = stamp+20_000_000
        return sensor.detect(stamp, info, image, CAM, None, None, None, 300)

    try:
        first = process(gray, 10**9)
        assert entered.wait(2.) and not display.publish.called
        assert first['reason'] == 'ok' and first['exposure_to_result_ms'] == 20.
        assert {'border', 'pnp', 'native', 'detect', 'result_publish', 'preview_submit'} <= first['stages_ms'].keys()
        gray.fill(0)
        assert process(gray, 1_033_000_000)['reason'] == 'no_id'
        assert sensor.results.publish.call_count == 2 and not display.publish.called
    finally:
        release.set()
        sensor.close()
        writer.close()
    a, b = [call.args[0] for call in display.publish.call_args_list]
    assert sensor.preview.publish.call_args_list == display.publish.call_args_list
    assert a.header.stamp.nanosec == 0 and b.header.stamp.nanosec == 33_000_000
    assert a.encoding == b.encoding == 'bgr8'
    pixels = sensor.bridge.imgmsg_to_cv2(a)
    assert np.any(np.all(pixels[:30] == (70, 230, 70), axis=2))
    assert np.any(pixels[50:])
    assert not np.any(sensor.bridge.imgmsg_to_cv2(b)[50:])
    rows = list(map(json.loads, (tmp_path/'pnp_preview.jsonl').read_text().splitlines()))
    assert [r['stamp_ns'] for r in rows] == [10**9, 1_033_000_000]
    assert set(rows[0]['stages_ms']) == {'draw', 'encode', 'wait', 'publish'}


def test_writer_flushes_ordered_rows_and_survives_bad_diagnostic(tmp_path):
    log = DiagnosticWriter(tmp_path)
    log.enqueue(dict(stamp_ns=1))
    log.enqueue(dict(stamp_ns=float('nan')))
    log.enqueue(dict(stamp_ns=2))
    log.close()
    assert log.errors == 1 and not log.dropped and log.written == 2
    rows = list(map(json.loads, (tmp_path/'pnp_frames.jsonl').read_text().splitlines()))
    assert [r['stamp_ns'] for r in rows] == [1, 2]


def test_stage_summary_has_independent_counts_and_tail(tmp_path):
    log = DiagnosticWriter(tmp_path)
    for i in range(151):
        stages = dict(convert=.3)
        if i % 2:
            stages['border'] = .8
        log.enqueue(dict(stamp_ns=i, stages_ms=stages))
    log.close()
    a, b = map(json.loads, (tmp_path/'pnp_timing.jsonl').read_text().splitlines())
    assert a['source'] == 'frames' and a['count'] == 150
    assert a['ms']['border'] == dict(n=75, p50=.8, p95=.8, peak=.8)
    assert b['count'] == 1 and b['ms']['convert']['n'] == 1 and 'border' not in b['ms']
