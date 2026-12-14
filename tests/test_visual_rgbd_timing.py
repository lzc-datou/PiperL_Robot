"""Exposure timing, dropout resilience and pixel-only local simulated detection."""
import json
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
import yaml

from scripts.task.common.aruco import Camera, aruco_dictionary
from scripts.task.visual_servo.aruco_detector import RGBDProcessor
from scripts.task.visual_servo.geometry import DepthTargetGeometry, SIM_FRAME, settings
from scripts.task.visual_servo.observation import WorkpointMotion
from scripts.task.visual_servo.scene import K, marker_texture

PROFILE = Path(__file__).resolve().parents[1]/'scripts/task/visual_servo/config/combined_qp_sim.yaml'


def test_irregular_exposure_does_not_freeze_a_smooth_tilt():
    config = settings(PROFILE)
    tracker = DepthTargetGeometry(config, np.eye(4))
    motion = WorkpointMotion(config, adaptive=True)
    tracker.normal = np.array([0., 0., 1.])
    for t in [0., .04, .08, .12, .16, .28, .32, .36, .40, .44]:
        n = Rotation.from_rotvec([.20*t, 0., 0.]).apply([0., 0., 1.])
        assert tracker.accept_motion_normal(t, n)
        direction = tracker.moving_normal()
        motion.update(t, -.15*direction, -.15*direction, normal=direction)
        if t >= .28:
            assert .15*np.linalg.norm(direction-n) < .0001
        if t >= .40:
            assert motion.rotation_motion[0, 0] == pytest.approx(.20, abs=.02)
    assert not tracker.accept_motion_normal(.48, np.array([1., 0., 0.]))
    assert tracker.accept_motion_normal(.92, n)
    assert len(tracker.normal_motion) == 1
    _, ff = motion.update(.92, -.15*n, -.15*n, normal=n)
    np.testing.assert_array_equal(ff, 0.)
    assert motion.rotation_motion is None


def test_departure_uses_two_coherent_displacements_and_rejects_spikes():
    t = np.arange(-5, 1)*.04
    points = np.zeros((6, 3))
    points[-1, 0] = .000144
    assert WorkpointMotion._departure(t, points) is None
    points[-2, 0] = -.000016
    assert WorkpointMotion._departure(t, points) is None
    points[-2, 0] = .000016
    v, a = WorkpointMotion._departure(t, points)
    np.testing.assert_allclose(v, [.0048, 0., 0.])
    np.testing.assert_allclose(a, [.08, 0., 0.])
    points[1, 1] = .0001
    assert WorkpointMotion._departure(t, points) is None
    assert WorkpointMotion._departure(t*3., points) is None


def test_local_chessboard_depth_and_center_share_the_exposure():
    from scripts.task.visual_servo.scene import render_board
    cfg = settings(PROFILE)
    node = Mock()
    node.create_publisher.side_effect = lambda *args: Mock(get_subscription_count=lambda: 0)
    node.get_clock.return_value.now.return_value.nanoseconds = 1_015_000_000
    sensor = RGBDProcessor(node, cfg, chess=True, sim=True)
    header = Header(frame_id=SIM_FRAME, stamp=Time(sec=1))
    info = CameraInfo(header=header, height=480, width=640, k=K.ravel().tolist(),
                      distortion_model='plumb_bob', d=[0.]*5)
    camera = Camera(640, 480, K, np.zeros(5))
    pose = np.eye(4)
    pose[:2, 3] = -.5*(np.array(cfg['pattern'])-1)*cfg['size']
    pose[2, 3] = .32
    gray = render_board(pose, cfg)[:, :, 0].copy()
    depth = np.full_like(gray, .32, dtype=np.float32)
    sensor.detect(1_000_000_000, info, gray, camera, depth, camera, np.eye(4), None)
    sensor.misses.publish.assert_not_called()
    measured = sensor.results.publish.call_args.args[0]
    centers = sensor.center_frames.publish.call_args.args[0]
    assert measured.header == header == centers.header
    assert measured.pose.position.z == pytest.approx(.32, abs=1e-5)
    np.testing.assert_allclose(centers.markers[0].center, [0., 0., .32], atol=.001)


def test_local_detector_needs_pixels_and_depth_and_forwards_exposure():
    cfg = settings(PROFILE)
    node = Mock()
    node.create_publisher.side_effect = lambda *args: Mock(get_subscription_count=lambda: 0)
    node.get_clock.return_value.now.return_value.nanoseconds = 1_015_000_000
    display = Mock(get_subscription_count=lambda: 1)
    sensor = RGBDProcessor(node, cfg, chess=False, sim=True, display=display)
    header = Header(frame_id=SIM_FRAME, stamp=Time(sec=1, nanosec=115))
    info = CameraInfo(header=header, height=480, width=640, k=K.ravel().tolist(),
                      distortion_model='plumb_bob', d=[0.]*5)
    camera = Camera(640, 480, K, np.zeros(5))
    gray = np.full((480, 640), 255, dtype=np.uint8)
    depth = np.full_like(gray, .22, dtype=np.float32)

    def read():
        sensor.detect(1_000_000_115, info, gray, camera, depth, camera, np.eye(4), 200)
        return sensor.results.publish.call_args.args[0]

    assert not read().markers
    gray[176:304, 256:384] = marker_texture(aruco_dictionary(sensor.dictionary), 200)
    message = read()
    assert list(message.detected_ids) == [200]
    assert len(message.markers) == 1 and message.markers[0].id == 200
    assert message.markers[0].center[2] == pytest.approx(.22, abs=1e-5)
    assert message.header == header == display.publish.call_args.args[0].header
    depth.fill(0.)
    message = read()
    assert list(message.detected_ids) == [200] and not message.markers
    node.get_clock.return_value.now.return_value.nanoseconds = 1_500_000_000
    read()
    assert sensor.results.publish.call_count == 3
    assert display.publish.call_count == 3


@pytest.mark.parametrize('replacement', [dict(sim_servo=None), dict(sim_camera_hz=60),
                                        dict(sim_local_rgbd='true'), dict(sim_camera_hz=True)])
def test_local_image_profile_requires_unified_sim(tmp_path, replacement):
    raw = yaml.safe_load(PROFILE.read_text())
    raw.update(replacement)
    path = tmp_path/'bad.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='sim_local_rgbd|sim_camera_hz|进程内'):
        settings(path)


def test_crop_preserves_visible_pixels_including_edges():
    from scripts.task.visual_servo.scene import render_aruco
    rng = np.random.default_rng(419)
    textures = {200: marker_texture(aruco_dictionary('DICT_5X5_1000'), 200)}
    for _ in range(20):
        pixels = np.array([[-60., -60.], [60., -60.], [60., 60.], [-60., 60.]])
        pixels += rng.uniform(-25., 25., (4, 2))+rng.uniform([-100., -100.], [740., 580.])
        markers = [(200, None, pixels)]
        np.testing.assert_array_equal(render_aruco(markers, textures, crop=True), render_aruco(markers, textures))


def test_registered_depth_preserves_native_plane():
    from scripts.task.common.board_depth import fit_native
    from scripts.task.visual_servo.scene import render_depth
    camera = Camera(640, 480, K, np.zeros(5))
    other = Camera(640, 480, K.copy(), np.zeros(5))
    corners = np.array([[210.3, 152.8], [402.7, 127.3], [447.8, 350.1], [180.2, 311.8]])
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_rotvec([.18, -.07, .32]).as_matrix()
    transform[2, 3] = .215
    depth = render_depth([(transform, corners)])
    a = fit_native(200, 1., corners, camera, depth, camera, np.eye(4))
    b = fit_native(200, 1., corners, camera, depth, other, np.eye(4))
    for key in ('center', 'normal', 'corners'):
        np.testing.assert_allclose(getattr(a, key), getattr(b, key), atol=1e-10)


def test_depth_can_confirm_subpixel_start_only_at_matching_exposures():
    samples = np.arange(6)*.034
    t = samples-samples[-1]
    points = np.zeros((6, 3))
    points[-2, 0], points[-1, 1] = .000003, .000080
    angles = [0., 0., 0., 0., .00001, .00020]
    axes = Rotation.from_euler('x', angles).apply([0., 0., 1.])
    assert WorkpointMotion._departure(t, points) is None
    assert WorkpointMotion._departure(t, points, list(zip(samples, axes))) is not None
    samples[1] += .01
    assert WorkpointMotion._departure(t, points, list(zip(samples, axes))) is None
    samples[1] -= .01
    axes[-2] = axes[0]
    assert WorkpointMotion._departure(t, points, list(zip(samples, axes))) is None


def test_turn_preview_requires_distinct_fresh_changes_and_only_brakes():
    from servo_tracking.cartesian_control import load_control_config
    from scripts.task.visual_servo.exposure_control import ExposureController
    control = load_control_config(PROFILE.parent/'control_velocity.yaml')
    control.update(linear_acceleration=.55, angular_acceleration=np.deg2rad(65.))
    ctrl = ExposureController(control, nominal_period=.01)
    v = np.array([.05, 0., 0.])
    u = np.array([1., 0., 0.])
    for stamp, accel in [(1., .04), (1.03, .02), (1.03, .02)]:
        np.testing.assert_array_equal(ctrl._turn_preview(stamp, v, accel*u, .1, .275), 0.)
    preview = ctrl._turn_preview(1.06, v, -.02*u, .1, .275)
    assert -.12*.275*.1 <= preview[0] < 0.
    np.testing.assert_array_equal(preview[1:], 0.)
    np.testing.assert_array_equal(ctrl._turn_preview(1.06, -v, -.02*u, .1, .275), 0.)
    np.testing.assert_array_equal(ctrl._turn_preview(1.30, v, -.05*u, .1, .275), 0.)
    ctrl.reset()
    np.testing.assert_array_equal(ctrl._turn_preview(1.33, v, -.08*u, .1, .275), 0.)


def test_expired_approval_cannot_extend_preview():
    from servo_tracking.cartesian_control import load_control_config
    from scripts.task.visual_servo.exposure_control import ExposureController
    control = load_control_config(PROFILE.parent/'control_velocity.yaml')
    control.update(linear_acceleration=.55, angular_acceleration=np.deg2rad(65.))
    ctrl = ExposureController(control, nominal_period=.01)
    pose = np.r_[np.zeros(6), 1.]
    for t, a in [(1., .06), (1.033, .04), (1.066, .02)]:
        ctrl.update(pose, pose, t+.03, t, .5, measured_target_velocity=[.06, 0., 0.],
                    measured_target_acceleration=[a, 0., 0.])
    assert ctrl.motion_diagnostics['turn_trim_mps'] > 0.
    ctrl.update(pose, pose, t+.12, t, .5, measured_target_velocity=[.06, 0., 0.],
                measured_target_acceleration=[.02, 0., 0.])
    assert ctrl.motion_diagnostics['turn_trim_mps'] == 0.
    np.testing.assert_array_equal(ctrl.tracking_feedforward, 0.)
    np.testing.assert_array_equal(ctrl.desired_twist, 0.)


def test_session_report_distinguishes_capture_gaps_from_restarts(tmp_path):
    from scripts.task.visual_servo.combined_report import score
    config = dict(mode='sim', visual=dict(tracking_mode='normal_align', distance_m=.15))
    (tmp_path/'configuration.json').write_text(json.dumps(config))
    (tmp_path/'control_ticks.jsonl').write_text('')
    frame = dict(event='trial_observation', active=True, raw_normal=[0., 0., 1.],
                 raw_center_m=[0., 0., .15], tcp_pose=[0., 0., 0., 0., 0., 0., 1.],
                 filtered_normal=[0., .006, .999982])
    rows = [dict(frame, stamp=s, generation=g, target_id=i) for s, g, i in
            [(1., 1, 200), (1.13, 1, 200), (2., 2, 200), (4., 2, 400)]]
    rows[-1]['raw_center_m'] = [.002, 0., .15]
    rows.append(dict(event='tracked_command', exposure_to_command_s=.041))
    (tmp_path/'tracking.jsonl').write_text('\n'.join(map(json.dumps, rows)))
    result = score(tmp_path)
    assert result['observation_gaps_over_100ms'] == 1
    assert result['longest_valid_observation_gap_s'] == pytest.approx(.13)
    assert result['normal_filter_offset_p95_mm'] == pytest.approx(.9, abs=.001)
    assert result['within_1mm_fraction'] == .75
    assert result['exposure_to_command_p95_ms'] == pytest.approx(41.)


def test_overload_recovery_respects_caps_and_resets_on_drop():
    from servo_tracking.cartesian_control import load_control_config
    from scripts.task.visual_servo.exposure_control import ExposureController
    control = load_control_config(PROFILE.parent/'control_velocity.yaml')
    control.update(linear_acceleration=.55, angular_acceleration=np.deg2rad(65.))
    ctrl = ExposureController(control, nominal_period=.01)
    pose = np.r_[np.zeros(6), 1.]
    last = np.zeros(6)
    for t in np.arange(1., 1.75, .01):
        output = ctrl.update(pose, pose, t, t-.04, .5, measured_target_velocity=[.11, 0., 0.],
                             measured_target_acceleration=[.46, 0., 0.], measured_target_speed_limit=.06,
                             measured_rotation_motion=([0., .48, 0.], [0., 1.3, 0.]))
        assert np.linalg.norm(ctrl.tracking_feedforward[:3]) <= .06+1e-10
        assert np.linalg.norm(output[:3]-last[:3]) <= .55*.5*.01+1e-10
        assert np.linalg.norm(output[3:]-last[3:]) <= np.deg2rad(65.)*.5*.01+1e-10
        last = output
    assert ctrl.overload_span > 0.
    ctrl.update(pose, pose, t+.01, t, .5, feedforward_active=False)
    assert ctrl.overload_span == ctrl.overload == 0.
    np.testing.assert_array_equal(ctrl.tracking_feedforward, 0.)


def test_slewed_normal_does_not_mask_deceleration_or_move_ik_target():
    config = settings(PROFILE)
    motion = WorkpointMotion(config, adaptive=True)
    times = np.arange(-4, 1)*.033
    axes = Rotation.from_euler('x', .46*times).apply([0., 0., 1.])
    observed = Rotation.from_euler('x', .02+.3*times-.6*times**2).apply([0., 0., 1.])
    points = -config['distance_m']*axes
    motion.normals.extend(zip(times, axes))
    motion.samples.extend(zip(times, points.copy()))
    v, a = motion._tilt_rates(list(zip(times, observed)))
    assert v[1] == pytest.approx(.045, abs=.001)
    assert a[1] == pytest.approx(-.18, abs=.002)
    np.testing.assert_array_equal([p for _, p in motion.samples], points)
    assert motion._tilt_rates(list(zip(times+.001, observed))) is None
    assert motion._tilt_rates(list(motion.normals)) is None
    observed[2] = [0., 0., 1.]
    assert motion._tilt_rates(list(zip(times, observed))) is None
