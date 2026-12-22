"""Offline sampling only. Never start ROS, the camera or a control stack."""
from concurrent.futures import Future
import json
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
import pytest
import yaml

from scripts.task.common.aruco import Camera
from scripts.task.visual_servo import camera_pnp
from scripts.task.visual_servo.pnp_capture import TrackingSamples


def test_exposure_profile_changes_only_duration():
    config = Path('scripts/task/visual_servo/config')
    baseline = yaml.safe_load((config/'camera_pnp_short.yaml').read_text())
    assert baseline['depth_module.exposure'] == 8000
    for ms in (2, 4):
        baseline['depth_module.exposure'] = ms*1000
        assert yaml.safe_load((config/f'camera_pnp_{ms}ms.yaml').read_text()) == baseline


@pytest.mark.parametrize('args,us,gain', [
    ([], None, None),
    (['--exposure-ms', '6'], 6000, 64),
    (['--gain', '80', '--exposure-ms', '4.125'], 4125, 80),
    (['--exposure-2ms'], 2000, 64),
    (['--exposure-4ms', '--gain', '96'], 4000, 96),
    (['--short-exposure'], 8000, 64),
])
def test_camera_pnp_launch_options(tmp_path, args, us, gain):
    with patch.object(camera_pnp, 'OUTPUT', tmp_path), patch.object(camera_pnp.os, 'execvp') as launch:
        camera_pnp.main(args)
    command = launch.call_args.args[1]
    assert command[:5] == ['bash', 'scripts/tools/handeye_calibration/session.sh', 'camera',
                           '--color-only', '--camera-options']
    profile = Path(command[5])
    assert profile.parent == (tmp_path if us else camera_pnp.CONFIG)
    options = yaml.safe_load(profile.read_text())
    assert options.get('depth_module.enable_auto_exposure', True) is (us is None)
    assert options.get('depth_module.exposure') == us
    assert options.get('depth_module.gain') == gain
    assert options['enable_sync'] is options['depth_module.global_time_enabled'] is False


@pytest.mark.parametrize('args', [
    '--exposure-ms 0', '--exposure-ms -4', '--exposure-ms inf', '--exposure-ms nan',
    '--exposure-ms 0.1234', '--gain 64', '--exposure-ms 4 --gain -2',
    '--exposure-ms 4 --gain 1.5', '--exposure-ms 4 --short-exposure',
])
def test_bad_camera_pnp_arguments_never_launch(args):
    with patch.object(camera_pnp.os, 'execvp') as launch, pytest.raises(SystemExit) as error:
        camera_pnp.main(args.split())
    assert error.value.code == 2
    launch.assert_not_called()


def test_tracking_samples_keep_same_frame_pixels_and_failure(tmp_path):
    sampler = TrackingSamples(tmp_path)
    gray = np.arange(256, dtype=np.uint8).reshape(16, 16)
    camera = Camera(16, 16, np.eye(3), np.zeros(5))
    def emit(i, locked=300, success=True):
        sampler.add(10**9+i*33_333_333, i, gray, camera, dict(actual_exposure=2000, frame_number=i),
                    locked, dict(reason='ok', ids=[300]) if success else dict(reason='no_id', ids=[]))
        for job in sampler.pending:
            job.result()
    try:
        emit(0, None)
        emit(1, None)
        for i in range(2, 13):
            emit(i)
        emit(13, success=False)
        emit(154)
    finally:
        sampler.close()
    rows = list(map(json.loads, (sampler.path/'frames.jsonl').read_text().splitlines()))
    assert [r['header_ns'] for r in rows] == [0, *range(2, 12), 13, 154]
    assert rows[-2]['kind'] == 'failure' and rows[-2]['reason'] == 'no_id'
    for row in rows:
        assert row['metadata']['frame_number'] == row['header_ns']
        assert row['file'] == str(row['stamp_ns'])+'.png'
        np.testing.assert_array_equal(cv2.imread(str(sampler.path/row['file']), 0), gray)


def test_full_sample_queue_drops_without_waiting(tmp_path):
    sampler = TrackingSamples(tmp_path)
    try:
        with patch.object(sampler.writer, 'submit', return_value=Future()):
            for i in range(10):
                sampler.add(i+1, i, np.zeros((2, 2), np.uint8), Camera(2, 2, np.eye(3), np.zeros(5)),
                            {}, 300, dict(reason='ok', ids=[300]))
        assert len(sampler.pending) == 8 and sampler.dropped == 2
    finally:
        sampler.pending.clear()
        sampler.close()
