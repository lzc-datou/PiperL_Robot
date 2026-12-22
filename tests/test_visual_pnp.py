"""Single 60 mm print, no camera or real arm in this test module."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import cv2
import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from scripts.task.common.aruco import Board, aruco_dictionary, square_corners
from scripts.task.visual_servo import aruco, sim_trajectory
from scripts.task.visual_servo.geometry import (CameraTarget, TargetContinuity, TargetGeometry, matrix, settings,
                                               validate_control_mode)
from scripts.task.visual_servo.observation import ExposureJoints, ExposureReader
from scripts.task.visual_servo.pnp import ObservationWindow, SquarePnP, select_pose, solve_square
from scripts.task.visual_servo.pnp_views import compare as compare_views
from scripts.task.visual_servo.sim_replay import SensorReplay
from scripts.task.visual_servo.sim_rgb import ColorRenderer, d405
from tests.visual_acceptance import meets_one_mm
from tests.visual_pnp_batch import feedback_peak, joint_metrics, mock_comparison, profile
from tests.visual_s2r import CONFIG

SIZE = .06
TAG = 400
CAM = d405()
OPTIONS = aruco.aruco_settings(settings(CONFIG/'pnp_real.yaml'))


def square(center=(.006, .025, .22), angles=(22., 5., -8.), key=TAG):
    r = Rotation.from_euler('xyz', angles, degrees=True).as_matrix() @ np.diag([1., -1., -1.])
    xyz = np.array(center)+square_corners(SIZE) @ r.T
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = r, center
    return key, pose, CAM.project(xyz), xyz, SIZE


@pytest.fixture(scope='module')
def renderer():
    return ColorRenderer(CAM)


def render(renderer, *markers):
    dictionary = aruco_dictionary(OPTIONS[0])
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    textures = {m[0]: generate(dictionary, m[0], 128) for m in markers}
    return renderer.render(markers, textures)[:, :, 0].copy()


def fit():
    return aruco.SquareDetector(OPTIONS, fit_edges=True, pnp_solver='ippe_lm')


@pytest.mark.parametrize('center,angles', [
    ((0., 0., .24), (0., 0., 0.)), ((-.035, -.04, .20), (13., -8., 75.)),
    ((.024, .015, .31), (-24., 10., -60.)), ((0., .014, .185), (32., 14., 152.))])
def test_synthetic_projection_frame_sign_and_standoff(center, angles):
    key, pose, uv, xyz, size = square(center, angles)
    b = solve_square(CAM, uv, size, key, 1.)
    np.testing.assert_allclose(b.center, center, atol=1e-7)
    np.testing.assert_allclose(b.corners, xyz, atol=1e-7)
    assert b.normal @ pose[:3, 2] > .999999 and b.reprojection_px < .001
    msg = SimpleNamespace(center=b.center, corners=b.corners.ravel(), normal=b.normal, reprojection_px=b.reprojection_px)
    target = aruco.camera_target(msg, pnp=True)
    cfg = settings(CONFIG/'pnp_real.yaml')
    tool = np.eye(4)
    tool[:3, :3] = Rotation.from_euler('x', .4).as_matrix()
    raw = TargetGeometry(cfg, np.eye(4)).measure(tool, target)
    np.testing.assert_allclose(raw.pose[:3], tool[:3, :3] @ (b.center+.15*b.normal), atol=1e-8)
    np.testing.assert_allclose(matrix(raw.pose)[:3, 2], -tool[:3, :3] @ b.normal, atol=1e-8)


def test_ippe_alternate_requires_recent_same_identity_and_consistent_normal():
    a = solve_square(CAM, square()[2], SIZE, TAG, 1.)
    b = replace(a, normal=Rotation.from_euler('x', .21).apply(a.normal), reprojection_px=.05)
    for previous in [None, replace(a, stamp=.79), replace(a, id=10, stamp=.95), a]:
        with pytest.raises(ValueError):
            select_pose([a, b], previous)
    assert select_pose([a, b], replace(b, stamp=.95)) is b
    assert select_pose([a, replace(b, reprojection_px=.9)]) is a
    assert select_pose([a, replace(a, reprojection_px=.01)]) is a


def test_invalid_or_occluded_square_never_reuses_pose():
    track = SquarePnP('ippe_lm', 1.)
    uv = square()[2]
    track.measure(TAG, 1., uv, CAM, SIZE)
    for bad in [uv[::-1], uv*0., uv[:3], np.full_like(uv, np.nan), uv+[900, 0],
                uv+[[0, 0], [0, -12], [0, 0], [0, 0]]]:
        with pytest.raises(ValueError):
            track.measure(TAG, 1.03, bad, CAM, SIZE)
        assert track.previous is None
    with pytest.raises(ValueError):
        solve_square(CAM, uv, .006, TAG, 2.)


@pytest.mark.parametrize('center,angles,blur', [
    ((.004, .042, .215), (26., 0., 0.), 0.), ((-.024, .011, .174), (-22., 11., 26.), .7),
    ((.025, -.006, .26), (16., 19., -14.), 1.2), ((0., .01, .31), (37., -20., 90.), .6)])
def test_full_field_search_and_native_edges(renderer, center, angles, blur):
    item = square(center, angles)
    gray = render(renderer, item)
    if blur:
        gray = cv2.GaussianBlur(gray, (7, 7), blur)
        gray = np.clip(.65*gray+26.+np.random.default_rng(33).normal(0, 2, gray.shape), 0, 255).astype('uint8')
    detector = fit()
    with patch('scripts.task.visual_servo.aruco.fit_native', side_effect=AssertionError('unexpected depth')):
        hits, solved = detector.detect(gray, CAM, 1.)
    assert len(hits) == len(solved) == 1
    board = solved[TAG][0]
    assert np.linalg.norm(board.center-center) < .0006
    assert np.linalg.norm(board.center+.15*board.normal-center-.15*item[1][:3, 2]) < .001
    assert board.reprojection_px < .2
    assert detector.detect(np.full_like(gray, 255), CAM, 1.03) == ([], {})
    assert detector.pnp.previous is None


def test_pnp_fits_undistorted_edge_rays_but_returns_raw_pixels(renderer):
    detector = fit()
    errors = []
    for i, roll in enumerate(range(-35, 36, 7)):
        marker = square((.004, .042, .215), (26., 0., roll))
        gray = render(renderer, marker)
        original = detector.read(gray)[0][1]
        raw = aruco.refine_border(gray, original)
        corrected = aruco.refine_border(gray, original, camera=CAM)
        pixels, boards = detector.detect(gray, CAM, 1.+.033*i)
        np.testing.assert_allclose(pixels[0][1], corrected, atol=1e-6)
        np.testing.assert_allclose(corrected, marker[2], atol=.10)
        a = solve_square(CAM, raw, SIZE, TAG, 1.)
        b = boards[TAG][0]
        errors.append([np.linalg.norm(v.center-marker[1][:3, 3]) for v in (a, b)])
    before, after = np.sqrt(np.mean(np.square(errors), axis=0))
    assert after < .00005 and after < .6*before
    pinhole = replace(CAM, distortion=np.zeros(5))
    np.testing.assert_array_equal(aruco.refine_border(gray, original, camera=pinhole), raw)


def test_pnp_fits_small_edges_and_declines_unreliable_borders(renderer):
    item = square((.004, .075, .40), (26., 0., 10.))
    detector = fit()
    gray = render(renderer, item)
    quad = detector.read(gray)[0][1]
    assert 36. < np.min(np.linalg.norm(quad-np.roll(quad, 1, axis=0), axis=1)) < 60.
    assert aruco.refine_border(gray, quad) is quad  # RGB-D still has its own threshold.
    _, solved = detector.detect(gray, CAM, 1.)
    board = solved[TAG][0]
    truth = item[1][:3, 3]+.15*item[1][:3, 2]
    assert np.linalg.norm(board.center+.15*board.normal-truth) < .0006
    # Keep the identity visible in the preview, but never output an unrefined
    # pose after an occlusion or a frame with too few pixels per cell.
    detector.read = Mock(return_value=[(TAG, quad)])
    ids, solved = detector.detect(np.full_like(gray, 128), CAM, 1.033)
    assert len(ids) == 1 and not solved and detector.pnp.previous is None
    assert aruco.refine_border(gray, quad*.5, camera=CAM) is None


@pytest.mark.parametrize('second', [TAG, 100])
def test_multiple_prints_rejected_including_duplicate_id(renderer, second):
    gray = render(renderer, square((-.062, 0., .22)), square((.065, .016, .24), key=second))
    hits, solved = fit().detect(gray, CAM, 1.)
    assert len(hits) == 2 and not solved


def test_profiles_isolate_data_and_keep_joint_qp(tmp_path):
    real = settings(CONFIG/'pnp_real.yaml')
    sim = settings(CONFIG/'pnp_sim.yaml')
    exact = settings(CONFIG/'pnp_current_sim.yaml')
    slow = settings(CONFIG/'pnp_slow_sim.yaml')
    assert slow == dict(sim, sim_target_rate=.15, default_speed_scale=.10)
    validate_control_mode(slow, 'sim', True)
    with pytest.raises(ValueError):
        validate_control_mode(slow, 'real', True)
    assert len({aruco.frame_topic(c) for c in (real, exact, {})}) == 3
    assert aruco.frame_topic(real) == aruco.frame_topic(sim)
    assert real['default_speed_scale'] == .1
    for cfg in (sim, exact):
        assert cfg['default_speed_scale'] == .5
        for key in ('metric_prediction_gain', 'tracking_response_s', 'mit_feedforward_gain'):
            assert cfg[key] == real[key]
        assert cfg['sim_normal_gain'] == real['normal_gain']
    for cfg in (sim, exact, real):
        assert cfg['tracking_mode'] == 'normal_align' and cfg['roll_relief'] and cfg['dynamic_view']
        assert cfg.get('joint_solver', cfg.get('sim_servo')) == 'unified'
        assert cfg['joint_filter'] == 'bounded' and cfg['aruco']['marker_size_m'] == SIZE
        assert TargetContinuity(cfg).metric is not None
    validate_control_mode(real, 'observe', False)
    validate_control_mode(real, 'real', True)
    for cfg in (sim, exact):
        validate_control_mode(cfg, 'sim', True)
        for mode in ('real', 'live-sim', 'observe'):
            with pytest.raises(ValueError):
                validate_control_mode(cfg, mode, True)
    for bad in ({'depth_trend': True}, {'square_motion': True}, {'roll_relief': False},
                {'dynamic_view': False}, {'pnp_solver': 'iterative'}, {'sim_rgb_noise': 'unknown'},
                {'sim_target_rate': .09}, {'sim_target_rate': True}, {'sim_target_rate': 1.01}):
        path = tmp_path/'pnp.yaml'
        path.write_text(yaml.safe_dump({**profile('rgb', 'still'), **bad}))
        with pytest.raises(ValueError):
            settings(path)
    for bad in ({'marker_size_m': .14}, {'dictionary': 'DICT_4X4_50'}, {'marker_sizes_m': {TAG: .14}},
                {'max_reprojection_px': 3.}):
        board = yaml.safe_load((CONFIG/'board_config.yaml').read_text())
        board['aruco'].update(bad)
        board_file = tmp_path/'board.yaml'
        board_file.write_text(yaml.safe_dump(board))
        path.write_text(yaml.safe_dump({**profile('rgb', 'still'), 'board_config': str(board_file)}))
        with pytest.raises(ValueError):
            settings(path)


def test_color_trace_keeps_old_arrival_perturbation_without_mixing_spatial_sources():
    opts = profile('rgb', 'still')['sim_replay']
    x, y = SensorReplay(opts, rgb_noise='pnp_static'), SensorReplay(opts, rgb_noise='legacy_center')
    original = np.eye(4)
    original[2, 3] = .22
    a, _, av, ad = x.capture(1., original)
    b, _, bv, bd = y.capture(1., original)
    np.testing.assert_allclose(a[:3, 3]-original[:3, 3], x.color_trace[0, :3])
    np.testing.assert_allclose(b[:3, 3]-original[:3, 3], y.trace[0, :3])
    np.testing.assert_allclose(b[:3, :3], np.eye(3))
    assert not np.allclose(a[:3, :3], b[:3, :3])
    assert av == bv and ad == bd and original[2, 3] == .22


def test_repeats_rotate_the_trace_but_preserve_temporal_order():
    cfg = profile('rgb', 'combined', seed=1214)
    replay = SensorReplay(cfg['sim_replay'], rgb_noise='pnp_static')
    q = np.eye(4)
    for frame in range(150):
        pose, _, _, drop = replay.capture(1.+frame/30., q)
        ref = replay.color_trace[(37+frame) % len(replay.color_trace)]
        np.testing.assert_allclose(pose[:3, 3], ref[:3])
        np.testing.assert_allclose(Rotation.from_matrix(pose[:3, :3]).as_rotvec(), ref[3:], atol=1e-15)
        assert not drop


def test_smoothed_comparison_preserves_waypoints_and_cruise_speed():
    p = sim_trajectory.load()['profiles']
    assert p['translate']['keyframes'] == p['smooth_translate']['keyframes']
    assert 'blend_s' not in p['translate']
    def y(z, t):
        return sim_trajectory.offset_at(t, p[z])[1, 3]*1000
    for t in (.0, .5, 2.5, 3.5, 5.5, 6.5, 7.5, 8.):
        assert y('translate', t) == pytest.approx(y('smooth_translate', t))
    assert y('translate', 1.) == 0. < y('smooth_translate', 1.)
    curve = [y('smooth_translate', t) for t in np.arange(0., 8., .01)]
    assert max(abs(np.diff(curve)))/.01 == pytest.approx(24.)
    assert max(abs(np.diff(curve, n=2)))/.01**2 < 48.


def test_calibrated_display_reference_does_not_use_the_nominal_connector_rim():
    from tests.visual_demo import verify_tool
    profile = dict(position_m=[.002, -.059, .084], orientation_xyzw=[0., 0., 0., 1.])
    flange = np.tile(np.eye(4), (2, 1, 1))
    flange[1, :3, :3] = Rotation.from_rotvec([.3, -.1, .2]).as_matrix()
    flange[1, :3, 3] = [.4, -.2, .1]
    transform = np.eye(4)
    transform[:3, 3] = profile['position_m']
    transform[:3, :3] = Rotation.from_quat(profile['orientation_xyzw']).as_matrix()
    verify_tool(flange, flange @ transform, profile)
    with pytest.raises(ValueError, match='标定'):
        verify_tool(flange, flange, profile)
    with pytest.raises(ValueError, match='标定'):
        verify_tool(flange, flange @ transform, dict(profile, orientation_xyzw=[0., 1., 0., 0.]))
    nominal = np.eye(4)
    nominal[:3, 3] = [0., .082, -.060]
    nominal[:3, :3] = Rotation.from_euler('x', -np.pi/2).as_matrix()
    verify_tool(flange, flange @ nominal, None)
    with pytest.raises(ValueError, match='前端圆孔'):
        verify_tool(flange, flange @ transform, None)


@pytest.mark.parametrize('case', ['translate', 'combined'])
@pytest.mark.parametrize('rate', [.15, .20])
def test_slow_reference_keeps_the_full_path_and_wall_time(case, rate):
    from scripts.task.visual_servo.scene import Fixture
    from tests.visual_demo import reference_offset
    cfg = dict(profile('rgb', case), sim_target_rate=rate)
    with pytest.raises(ValueError):
        validate_control_mode(cfg, 'real', True)
    board = SimpleNamespace(sync_start=True, started=3., manual=None, motion=None, cfg=cfg)
    meta = dict(profile=sim_trajectory.load()['profiles'][case], target_rate=rate)
    for original_time in np.linspace(0., 8., 81):
        dt = original_time/rate
        expected = sim_trajectory.offset_at(original_time, meta['profile'])
        np.testing.assert_allclose(Fixture.board_offset(board, 3.+dt), expected, atol=1e-13)
        np.testing.assert_allclose(reference_offset(meta, dt), expected, atol=1e-13)
    assert sim_trajectory.trial_duration(meta['profile'], 1)/meta['target_rate'] == pytest.approx(8./rate)
    assert 'sim_target_rate' not in settings(CONFIG/'pnp_sim.yaml')


@pytest.mark.parametrize('case', ['combined', 'reversal'])
def test_smooth_sine_is_only_a_phase_ramp(case):
    profiles = sim_trajectory.load()['profiles']
    original, smooth = profiles[case], profiles['smooth_'+case]
    assert original['sine'] == smooth['sine']
    delta = .5*(smooth['ramp_s']-original['ramp_s'])
    for t in np.linspace(smooth['ramp_s'], 8., 41):
        np.testing.assert_allclose(sim_trajectory.offset_at(t, smooth),
                                   sim_trajectory.offset_at(t-delta, original), atol=1e-13)
    with pytest.raises(ValueError):
        sim_trajectory.validate_profile(dict(smooth, ramp_shape='arbitrary'))


def test_frontal_fallback_allowed_only_on_front_parallel_square():
    # A singular exactly frontal seed needs the validated iterative fallback.
    with patch('cv2.solvePnPGeneric', return_value=(0, (), (), None)):
        b = solve_square(CAM, square((0., 0., .215), (0., 0., 0.))[2], SIZE, TAG, 1.)
        assert b.reprojection_px < 1e-4
        with pytest.raises(ValueError, match='IPPE'):
            solve_square(CAM, square()[2], SIZE, TAG, 1.)


def test_malformed_pnp_message_is_not_a_center_only_observation():
    b = solve_square(CAM, square()[2], SIZE, TAG, 1.)
    for field in (dict(normal=np.zeros(3)), dict(reprojection_px=np.nan), dict(reprojection_px=1.01),
                  dict(center=b.center+[.001, 0., 0.]), dict(corners=b.corners[::-1]),
                  dict(normal=-b.normal), dict(corners=np.zeros((4, 3)))):
        with pytest.raises(ValueError):
            aruco.camera_target(replace(b, **field), pnp=True)


def test_exposure_reader_only_narrows_trusted_bracket():
    from servo_tracking.core import JOINTS
    model = SimpleNamespace(pose=lambda q: [q[0], 0., 0., 0., 0., 0., 1.])
    reader = ExposureJoints(model)

    def add(ns, position):
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns)),
                              name=JOINTS, position=[position]*6)
        reader.record(msg)
    past, future = (1., np.eye(4)), (1.04, np.eye(4))
    wide = [past, future]
    add(0, .1)
    add(10000000, .2)
    add(10000000, .8)
    add(30000000, .4)
    add(50000000, .5)
    match = reader.narrow(wide, 1.01)
    assert len(match) == 1 and match[0][1][0, 3] == .2
    refined = reader.narrow(wide, 1.02)
    np.testing.assert_allclose([r[0] for r in refined], [1.01, 1.03])
    assert reader.narrow([past], 1.01)[0] is past
    assert reader.narrow(wide, 1.04)[-1] is future
    assert reader.narrow(wide, 1.035)[-1] is future
    add(20000000, .7)
    assert not reader.samples


def test_exposure_queue_is_nonblocking_and_bounded():
    reader = ExposureReader.__new__(ExposureReader)
    ExposureJoints.__init__(reader, Mock())
    reader.sub = MagicMock()
    reader.record = Mock()
    take = reader.sub.handle.take_message
    take.return_value = ('sample', {})
    bracket = [(1., np.eye(4)), (1.02, np.eye(4))]
    assert reader.narrow(bracket, 1.02) is bracket
    assert not take.called
    reader.narrow(bracket, 1.01)
    assert reader.record.call_count == take.call_count == 32
    take.return_value = None
    reader.narrow(bracket, 1.01)
    assert reader.record.call_count == 32 and take.call_count == 33


def test_vectorized_kinematics_matches_fk_and_jacobian_with_tool_offset():
    from servo_tracking.core import JOINTS, RobotModel
    from scripts.task.visual_servo.constrained_control import KinematicsCache
    links = ['base_link', 'a', 'b', 'c', 'd', 'e', 'tcp_link']
    axes = ['0 0 1', '0 1 0', '0 -1 0', '1 0 0', '0 1 0', '0 0 1']
    body = ''.join(f'''<joint name="{joint}" type="revolute">
        <parent link="{links[i]}"/><child link="{links[i+1]}"/>
        <origin xyz="0.01 0.02 0.05" rpy="-0.2 0.03 0.05"/>
        <axis xyz="{axes[i]}"/><limit lower="-3" upper="3"/></joint>'''
                   for i, joint in enumerate(JOINTS))
    original = RobotModel('<robot>'+body+'</robot>', tip_offset=[.03, -.01, .044, .2, .1, -.03])
    cached = KinematicsCache(original)
    for q in np.random.default_rng(1234).uniform(-2., 2., (60, 6)):
        cached.pose(q).fill(0.)
        cached.jacobian(q).fill(0.)
        np.testing.assert_allclose(cached.pose(q), original.pose(q), atol=1e-13)
        np.testing.assert_allclose(cached.jacobian(q), original.jacobian(q), atol=1e-13)


def test_measured_rates_and_motion_history_restart():
    cfg = settings(CONFIG/'pnp_sim.yaml')
    tracker = TargetContinuity(cfg)
    geometry = TargetGeometry(cfg, np.eye(4))
    def target(y):
        return geometry.measure(np.eye(4), CameraTarget(np.array([0., y, .22]), np.array([0., 0., 1.])))
    for i in range(20):
        tracker.update(target(0.), 1.+.03*i)
    assert tracker.metric.still
    np.testing.assert_array_equal(tracker.metric.rates[0], np.zeros(3))
    for i in range(1, 28):
        tracker.update(target(.02*.03*i), 1.57+.03*i)
    assert not tracker.metric.still
    np.testing.assert_allclose(tracker.metric.rates[0], [0., .02, 0.], atol=1e-4)
    assert len(tracker.metric.samples) <= 20
    assert tracker.update(target(.20), 2.41) is None
    assert not tracker.metric.samples and tracker.metric.jerk is None
    tracker.update(target(.016), 2.44)
    np.testing.assert_array_equal(tracker.metric.rates[0], np.zeros(3))
    tracker.metric.update(2.6, target(.02))
    assert len(tracker.metric.samples) == 1
    tracker.reset()
    assert tracker.metric.rates is None and tracker.metric.anchor is None


def test_one_frame_noise_not_a_departure_from_rest():
    from scripts.task.visual_servo.metric_motion import departure
    t = np.arange(-18, 1)/30.
    work = np.zeros((len(t), 3))
    work[-1, 1] = .00023
    assert departure(t, work) is None
    work[:, 1] = .5*.06*np.square(np.maximum(t+.10, 0.))
    v, a, strength = departure(t, work)
    assert .002 < v[1] < .012 and .020 < a[1] <= .08 and strength > .3
    assert np.all(v[[0, 2]] == 0.) and np.all(a[[0, 2]] == 0.)


def test_operator_scale_reduces_derivative_noise_without_rescaling_motion():
    from scripts.task.visual_servo.metric_motion import MetricMotion
    geometry = TargetGeometry(settings(CONFIG/'pnp_sim.yaml'), np.eye(4))
    axis = np.array([0., 0., 1.])
    noise = np.random.default_rng(92).normal(0., .00007, 150)
    rates = []
    for scale in (.5, .1, 1.):
        estimator = MetricMotion(.15)
        estimator.set_speed_scale(scale)
        track = []
        for i, delta in enumerate(noise):
            sample = CameraTarget(np.array([0., .009*i/30.+delta, .22]), axis)
            estimator.update(1.+i/30., geometry.measure(np.eye(4), sample))
            v, a, _, _ = estimator.rates
            track.append(v[1]+.12*a[1])
        rates.append(np.array(track[30:]))
    np.testing.assert_array_equal(rates[0], rates[2])
    assert abs(rates[1].mean()-.009) < .0002
    assert rates[1].std() < .5*rates[0].std()
    for invalid in (.09, 1.1, np.nan):
        with pytest.raises(ValueError):
            estimator.set_speed_scale(invalid)


def test_one_mm_requires_complete_data_and_strict_boundary():
    good = dict(scenario='combined', coverage=True, normal_pass=True, solved_ticks=790,
                solver_p99_ms=1.3, peak_roll_deg=4., solver_brakes=0, invalid_ticks=0,
                missing_solver_ticks=0, servo_protection_ticks=0, joint_limited_ticks=0,
                interrupted_ticks=0, position_max_mm=.99, position_p95_mm=.7, position_rms_mm=.4,
                turn_overshoot_mm=.8)
    assert meets_one_mm(good)
    assert meets_one_mm(dict(good, peak_roll_deg=120.))
    for key in ('position_max_mm', 'position_p95_mm', 'position_rms_mm', 'turn_overshoot_mm'):
        for bad in (np.nan, None, 1., -1.):
            assert not meets_one_mm({**good, key: bad})
    assert not meets_one_mm({**good, 'scenario': 'still'})
    assert not meets_one_mm({**good, 'solver_p99_ms': 2.})
    assert not meets_one_mm({**good, 'error': 'failed before start'})
    assert not meets_one_mm({**good, 'coverage': False})
    assert not meets_one_mm({**good, 'interrupted_ticks': 1})
    assert not meets_one_mm({**good, 'reference_feasible_1mm': False})
    assert not meets_one_mm({**good, 'feedback_position_max_mm': 1.})
    assert not meets_one_mm({**good, 'feedback_position_max_mm': np.nan})
    probed = dict(good, probe_coverage=True, probe_angle_max_deg=.4,
                  probe_position_max_mm=.98, probe_position_p95_mm=.6, probe_position_rms_mm=.4)
    assert meets_one_mm(probed)
    assert not meets_one_mm(dict(probed, probe_coverage=False))
    assert not meets_one_mm(dict(probed, probe_angle_max_deg=2.01))
    assert not meets_one_mm(dict(probed, probe_position_max_mm=1.))
    assert not meets_one_mm(dict(probed, probe_position_rms_mm=None))
    for key in ('solver_p99_ms', 'peak_roll_deg', 'solved_ticks'):
        for bad in (None, np.nan, -1, True):
            assert not meets_one_mm({**good, key: bad})


def test_native_peak_includes_skewed_feedback_and_standoff_at_its_own_time():
    meta = dict(base=np.eye(4).tolist(), profile=sim_trajectory.load()['profiles']['combined'],
                distance=.15, target_rate=.2, epoch=117., duration_s=40.)
    def record(t, extra_mm):
        offset = sim_trajectory.offset_at(t/5., meta['profile'])
        tcp = offset[:3, 3]+.15*(np.array([0., 0., 1.])-offset[:3, 2])
        tcp[1] += extra_mm*.001
        return dict(feedback_stamp=117.+t, command_stamp=117.+t+.015, feedback_tcp_pose=tcp.tolist())
    rows = [record(-.002, 12.), record(.11, 0.), record(3.123, .5), record(39.995, 1.02), record(40., 13.)]
    result = feedback_peak(meta, rows)
    assert result['feedback_position_max_mm'] == pytest.approx(1.02)
    assert result['feedback_samples'] == 3 and result['feedback_peak_at_s'] == pytest.approx(39.995)
    with pytest.raises(ValueError):
        feedback_peak(meta, rows[::-1])
    with pytest.raises(ValueError):
        feedback_peak(meta, [])


def test_independent_probe_sees_a_peak_between_control_ticks():
    meta = dict(base=np.eye(4).tolist(), profile=sim_trajectory.load()['profiles']['still'],
                distance=.15, target_rate=1., epoch=1_795_095_811., duration_s=.1)
    t = np.arange(-1, 22)
    positions = np.zeros((len(t), 3))
    positions[t == 5, 0] = .00102
    trace = dict(stamp_ns=t*5_000_000+int(meta['epoch'])*10**9, tcp_m=positions,
                 axis=np.tile([0., 0., 1.], (len(t), 1)))
    ticks = [dict(feedback_stamp=meta['epoch']+.005*i, feedback_tcp_pose=[0., 0., 0.])
             for i in range(0, 20, 2)]
    result = joint_metrics(meta, trace, ticks)
    assert result['probe_matches'] == 10 and result['probe_coverage']
    assert result['probe_position_max_mm'] == pytest.approx(1.02)
    assert result['probe_peak_at_s'] == pytest.approx(.025, abs=1e-6)
    assert feedback_peak(meta, ticks)['feedback_position_max_mm'] == 0.
    assert not joint_metrics(meta, {k: v[:-3] for k, v in trace.items()}, ticks)['probe_coverage']
    with pytest.raises(ValueError, match='倒序'):
        joint_metrics(meta, {k: v[::-1] for k, v in trace.items()}, ticks)
    with pytest.raises(ValueError, match='不一致'):
        joint_metrics(meta, dict(trace, tcp_m=positions+.0001), ticks)


def test_sim_actuator_comparison_uses_only_identical_in_window_stamps():
    meta = dict(base=np.eye(4).tolist(), profile=sim_trajectory.load()['profiles']['still'],
                distance=.15, epoch=1_795_095_811., duration_s=.04)
    ns = int(meta['epoch'])*10**9+np.arange(-1, 10)*5_000_000
    before, after = np.zeros((2, len(ns), 3))
    before[[0, -1], 0] = after[[0, -1], 0] = 1.
    before[4, 0], before[5, 1] = .0003, .0001
    after[5, 1], after[6, 2] = .0012, .0022
    # At +25 ms timestamps differ by one ns. No interpolation or nearest-time match.
    raw_ns = ns.copy()
    raw_ns[6] += 1
    trace = dict(stamp_ns=ns, tcp_m=after, mock_stamp_ns=raw_ns, mock_tcp_m=before)
    assert mock_comparison(meta, {}) == {}
    result = mock_comparison(meta, trace)
    assert result['mock_matches'] == 7
    assert result['mock_position_max_mm'] == pytest.approx(.3)
    assert result['mock_paired_position_max_mm'] == pytest.approx(1.2)
    assert result['mock_at_paired_peak_mm'] == pytest.approx(.1)
    assert result['mock_separation_max_mm'] == pytest.approx(1.1)
    with pytest.raises(ValueError, match='倒序'):
        mock_comparison(meta, dict(trace, mock_stamp_ns=raw_ns[::-1]))


@pytest.mark.parametrize('distortion', [False, True])
def test_batched_view_check_matches_exact_projection_on_edges(distortion):
    from scripts.task.visual_servo.visibility import BoardView
    lens = CAM.distortion if distortion else np.zeros(5)
    info = SimpleNamespace(k=CAM.matrix.ravel(), d=lens, width=CAM.width, height=CAM.height,
                           distortion_model='plumb_bob')
    rng = np.random.default_rng(4251)
    ec = np.eye(4)
    ec[:3, :3] = Rotation.from_rotvec([.4, -.2, .05]).as_matrix()
    ec[:3, 3] = [.03, -.05, -.01]
    view = BoardView(info, ec, settings(CONFIG/'pnp_sim.yaml'))
    results = set()
    for i in range(180):
        tcp = np.eye(4)
        tcp[:3, :3] = Rotation.random(random_state=rng).as_matrix()
        tcp[:3, 3] = rng.uniform(-.3, .3, 3)
        camera = tcp @ ec
        pts = square_corners(SIZE)+rng.uniform([-.18, -.14, .12], [.18, .14, .28])
        corners = pts @ camera[:3, :3].T+camera[:3, 3]
        if i % 2:
            delta = rng.normal(0., .008, size=3)
            view.forecast = corners+delta, corners+2*delta
        else:
            view.forecast = None
        twist = rng.uniform(-1., 1., 6)*[.07, .07, .07, .4, .4, .4]
        pixels, _ = view.project(corners, camera)
        floor = min(view.margin(pixels), view.safe_margin)
        expected = next((k for k in (1., .5, .25)
                         if view.predicted_margin(corners, tcp, k*twist) >= floor), 0.)
        assert view.joint_scale_at(corners, tcp, twist) == expected
        results.add(expected)
    assert {0., 1.}.issubset(results)


def test_color_only_processor_reports_same_fields_in_preview_and_tracking(renderer):
    from sensor_msgs.msg import CameraInfo
    from scripts.task.visual_servo.aruco_detector import RGBDProcessor
    cfg = settings(CONFIG/'pnp_real.yaml')
    info = CameraInfo(width=640, height=480, distortion_model='plumb_bob',
                      k=CAM.matrix.ravel().tolist(), d=CAM.distortion.tolist())
    info.header.frame_id = cfg['frame']
    gray = render(renderer, square())
    for observe in (True, False):
        node = Mock()
        node.create_publisher.side_effect = lambda _, topic, __: Mock(topic=topic)
        node.get_clock().now().nanoseconds = 1_040_000_000
        processor = RGBDProcessor(node, cfg, chess=False, sim=False, observe=observe)
        processor.preview.get_subscription_count.return_value = 0
        assert processor.rgb_only
        assert processor.results.topic == ('/piper_servo/vision/aruco_observe' if observe else aruco.PNP_TOPIC)
        processor.detect(10**9, info, gray, CAM, None, None, None, TAG)
        msg = processor.results.publish.call_args.args[0]
        assert msg.header.stamp.sec == 1 and msg.header.frame_id == cfg['frame']
        assert msg.detected_ids.tolist() == [TAG] and len(msg.markers) == 1
        assert 0 <= aruco.camera_target(msg.markers[0], pnp=True).reprojection_px < 1.
        node.get_clock().now().nanoseconds = 2_000_000_000
        processor.detect(10**9, info, gray, CAM, None, None, None, TAG)
        assert processor.results.publish.call_count == 1


def test_rgb_exposure_pairs_exact_metadata_without_depth_or_hardware(renderer):
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header
    from scripts.task.visual_servo import aruco_detector as detector
    # Exercise the actual synchronizer, image conversion and exposure mapping
    # without creating a participant or requiring a physical camera.
    try:
        from realsense2_camera_msgs.msg import Metadata
    except ImportError:
        Metadata = SimpleNamespace
    channels = {}

    def subscribe(node, kind, name, **kwargs):
        channels[name] = detector.SimpleFilter()
        return channels[name]

    class OfflineSource(detector.ArucoSource):
        create_timer = Mock()
        create_subscription = Mock()
        get_publishers_info_by_topic = Mock(return_value=[])
        get_logger = Mock()
        get_clock = Mock()

        def create_publisher(self, kind, name, qos):
            return Mock(topic=name)

    cfg = settings(CONFIG/'pnp_real.yaml')
    with (patch.object(detector.Node, '__init__', return_value=None),
          patch.object(detector, 'Subscriber', side_effect=subscribe),
          patch.dict(sys.modules, {'realsense2_camera_msgs.msg': SimpleNamespace(Metadata=Metadata)})):
        node = OfflineSource(cfg, observe=True, simulated=False)
    color = cfg['color_topic']
    assert set(channels) == {color+'/metadata', color+'/camera_info'}
    node.create_subscription.assert_called_once()
    assert node.create_subscription.call_args.args[1] == color+'/image_raw'
    node.processor.preview.get_subscription_count.return_value = 0
    publish = node.processor.results.publish
    gray = render(renderer, square())
    rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
    epoch = 1_795_095_811_000_000_000
    for i in range(9):
        if i == 8:
            assert len(node.capture_timings) == publish.call_count == 4
            node.capture_timings.extend([node.capture_timings[-1]]*145)
        readout = epoch+i*33_000_000
        delivery = readout+(19_000_000 if i == 5 else 0)
        node.get_clock().now().nanoseconds = delivery+8_000_000
        sec, ns = divmod(delivery, 10**9)
        header = Header(frame_id=cfg['frame'], stamp=Time(sec=sec, nanosec=ns))
        image = node.bridge.cv2_to_imgmsg(rgb, 'rgb8')
        image.header = header
        info = CameraInfo(header=header, width=640, height=480, distortion_model='plumb_bob',
                          k=CAM.matrix.ravel().tolist(), d=CAM.distortion.tolist())
        data = dict(hw_timestamp=1_000_000+i*33_000, sensor_timestamp=996_000+i*33_000,
                    backend_timestamp=delivery//1000, actual_exposure=8000)
        meta = Metadata(header=header, json_data=json.dumps(data) if i != 6 else '{}')
        channels[color+'/camera_info'].signalMessage(info)
        before = publish.call_count
        node.image.signalMessage(image)
        assert publish.call_count == before
        if i == 4:
            wrong = Header(frame_id=cfg['frame'], stamp=Time(sec=sec, nanosec=ns+1))
            channels[color+'/metadata'].signalMessage(Metadata(header=wrong, json_data=meta.json_data))
            assert publish.call_count == before
        channels[color+'/metadata'].signalMessage(meta)
        if i < 3 or i == 6:
            assert publish.call_count == before
            continue
        assert publish.call_count == before+1
        frame = publish.call_args.args[0]
        assert detector.ArucoSource.key(frame) == readout-4_000_000
        assert frame.markers[0].id == TAG
    assert not node.capture_timings and publish.call_count == 5
    line = node.get_logger().info.call_args.args[0]
    assert '实测曝光中位数 8.000 ms' in line and '有效位姿 150/150' in line
    assert set(node.optics) == {'color'}


def test_inactive_view_comparison_preserves_standoff_and_excludes_active_data(tmp_path):
    config = dict(mode='real', frame='color', tcp_offset=[0.]*6,
                  visual=dict(pose_source='rgb_pnp', target='aruco', distance_m=.15, max_feedback_gap_s=.05),
                  extrinsic=dict(sha256='first', work_tcp_T_camera=np.eye(4).tolist()))
    folders = [tmp_path/'a', tmp_path/'b']
    for i, folder in enumerate(folders):
        folder.mkdir()
        (folder/'configuration.json').write_text(json.dumps(config))
        normal = Rotation.from_rotvec([0., .01*i, 0.]).apply([0., 0., 1.])
        rows = [dict(event='trial_observation', active=j >= 4, generation=2, target_id=100,
                     stamp=3.+.03*j, source_stamp=3.+.03*j, frame_id='base_link',
                     raw_normal=normal.tolist(), raw_center_m=[0., 0., .25],
                     tcp_pose=[.02*i, 0., 0., 0., 0., 0., 1.], bracket_s=.005, reprojection_px=.05)
                for j in range(6)]
        (folder/'tracking.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    data = compare_views(folders, 4)
    pair = data['pairs'][0]
    assert data['views'][1]['workpoint']['peak_mm'] == pytest.approx(0.)
    assert pair['tcp_shift_mm'] == pytest.approx(20.)
    assert pair['center_gap_mm'] == pytest.approx(0.)
    assert pair['workpoint_gap_mm'] == pytest.approx(300*np.sin(.005))
    assert pair['workpoint_delta_mm'][0] < 0.
    assert pair['normal_gap_deg'] == pytest.approx(np.rad2deg(.01))
    with pytest.raises(ValueError, match='开启跟踪前'):
        compare_views(folders, 5)
    with pytest.raises(ValueError, match='不同会话'):
        compare_views(folders[:1]*2, 4)
    config['extrinsic']['sha256'] = 'other'
    (folder/'configuration.json').write_text(json.dumps(config))
    with pytest.raises(ValueError, match='手眼'):
        compare_views(folders, 4)
    for key, value in [('target_id', 200), ('stamp', 2.), ('bracket_s', .1), ('raw_normal', None)]:
        bad = list(rows)
        bad[1] = {**rows[1], key: value}
        (folder/'tracking.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in bad))
        with pytest.raises(ValueError, match='预览|记录'):
            compare_views(folders, 4)


def test_read_only_statistics_never_mix_identities_or_hide_misses():
    window = ObservationWindow(.15)
    samples = []
    # Shift the centre in the direction opposite to the outward normal.
    # This moves the centre but leaves the desired work point fixed.
    for i in range(150):
        n = np.array([.001*(-1.)**i, 0., -np.sqrt(1.-.001**2)])
        c = np.array([0., 0., .1])-.15*n
        samples.append(Board(TAG, 1.+i/30., c, n, np.empty((4, 3))))
    for i, observation in enumerate(samples):
        result = window.add(None if i == 75 else observation)
        if i < 149:
            assert result is None
    assert result['valid'] == 149 and result['ids'] == [TAG]
    assert result['center_rms_mm'] == pytest.approx(.150, abs=.0001)
    assert result['workpoint_peak_mm'] < 1e-10
    assert result['longest_gap_ms'] == pytest.approx(2000./30.)
    for i, observation in enumerate(samples):
        result = window.add(replace(observation, id=TAG+i%2))
    assert result == dict(valid=150, ids=[TAG, TAG+1])
    for _ in range(150):
        result = window.add(None)
    assert result == dict(valid=0, ids=[])


def test_pnp_dock_summary_preserves_constraints_and_full_detail():
    from scripts.task.visual_servo.backend import LABEL, pnp_status
    for branch in LABEL:
        for mode, text in [('跟踪', branch), ('预览', '预览 · '+branch)]:
            state = pnp_status(text, branch, .13)
            assert state.splitlines() == [f'PnP {mode} · 法向偏差 0.1°', text]
        for state in ('已停止 · 预览 · '+branch, '接近关节边界，跟踪减速 · '+branch,
                      branch+' · 视野约束', branch+' · 零空间避限中', '等待新鲜棋盘帧 · 零速'):
            assert pnp_status(state, branch, 4.5) == state


def test_d405_color_only_arguments_without_device_access():
    from scripts.tools.handeye_calibration import cli
    options = CONFIG/'camera_pnp.yaml'
    with (patch('sys.argv', ['cli.py', 'camera', '--color-only', '--camera-options', str(options)]),
          patch.object(cli, 'ros_exec') as execute,
          patch.object(cli.subprocess, 'check_output', return_value=(
              'Device info:\n Name : D405\n Serial Number : 123\n Color 640x480 RGB8 @ 60 Hz\n'
              ' Color 1280x720 RGB8 @ 15 Hz\n Color 1280x720 RGB8 @ 30 Hz'))):
        cli.main()
        execute.assert_called_once()
        command = execute.call_args.args[0]
    assert 'enable_color:=true' in command and 'enable_depth:=false' in command
    assert 'depth_module.color_profile:=1280x720x30' in command
    assert 'depth_module.color_profile' not in yaml.safe_load(options.read_text())
    assert f'config_file:={options.resolve()}' in command
    assert not any('depth_profile' in arg for arg in command)
    config = yaml.safe_load(options.read_text())
    assert config['enable_sync'] is False and config['depth_module.global_time_enabled'] is False


def test_real_candidate_arguments_parsed_with_no_hardware_or_ros_launch():
    from scripts.task.visual_servo import run
    from tests.visual_s2r import ROOT
    handeye = ROOT/'scripts/tools/handeye_calibration/results/20261206_210625_540379'
    tcp = ROOT/'scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml'
    basic = ['run.py', '--config', str(CONFIG/'pnp_real.yaml')]
    args = [*basic, '--mode', 'real', '--effector-type', 'd405_connector', '--velocity-servo',
            '--predictive', '--record-trial', '--handeye-dir', str(handeye), '--tcp-file', str(tcp)]
    with (patch('sys.argv', args), patch.object(run, 'load_camera_messages'),
          patch('scripts.task.visual_servo.clock_health.preflight', return_value='') as clock,
          patch('scripts.task.servo_tracking.run.main', return_value=0) as launch):
        assert run.main() == 0
        clock.assert_called_once()
        argv = launch.call_args.args[0]
        opts = launch.call_args.kwargs['visual']
        assert argv[:2] == ['--mode', 'real'] and '--predictive' in argv
        assert str(CONFIG/'control_velocity.yaml') in argv
        assert opts['handeye_dir'] == str(handeye) and opts['visual_tcp_file'] == str(tcp)
        assert opts['visual_record_trial'] == 'true'
    with (patch('sys.argv', [*basic, '--mode', 'observe', '--observe-target', 'aruco']),
          patch.object(run, 'load_camera_messages'),
          patch('scripts.task.visual_servo.aruco_detector.run', return_value=0) as preview,
          patch('scripts.task.servo_tracking.run.main', side_effect=AssertionError('no motion'))):
        assert run.main() == 0
        assert preview.call_args.kwargs == {'observe': True}
        assert preview.call_args.args[0]['pose_source'] == 'rgb_pnp'
    with (patch('sys.argv', [*basic, '--mode', 'sim', '--sim-input', 'image', '--predictive', '--velocity-servo']),
          pytest.raises(SystemExit)):
        run.main()


def test_sim_only_startup_does_not_change_feedback_positions():
    from scripts.task.visual_servo.sim_actuator import SimActuator
    from servo_tracking.core import JOINTS
    from sensor_msgs.msg import JointState
    node = SimpleNamespace(warmup=True, monitor_seen=None, plant=SimpleNamespace(sample=lambda _, q: np.array(q)),
                           previous=None, out=Mock(), count_publishers=Mock(side_effect=[0, 1]))
    node.velocity_ready = lambda t: SimActuator.velocity_ready(node, t)
    for i in range(6):
        msg = JointState(name=list(JOINTS), position=[.1*i]*6)
        msg.header.stamp.sec, msg.header.stamp.nanosec = 1, 60_000_000*i
        SimActuator.update(node, msg)
        output = node.out.publish.call_args.args[0]
        assert output.header == msg.header
        np.testing.assert_array_equal(output.position, msg.position)
        if i < 5:
            assert not output.velocity
        else:
            np.testing.assert_allclose(output.velocity, np.full(6, .1/.06))


def test_observation_only_recording_dispatch(monkeypatch):
    from scripts.task.visual_servo import run
    with (patch.object(run, 'load_camera_messages'),
          patch('scripts.task.visual_servo.aruco_detector.run') as observer,
          patch('scripts.task.servo_tracking.run.main', side_effect=AssertionError('robot launch'))):
        argv = ['run.py', '--config', str(CONFIG/'pnp_real.yaml'), '--observe-target', 'aruco',
                '--mode', 'observe', '--capture-pnp', '--start-camera']
        monkeypatch.setattr(sys, 'argv', argv)
        run.main()
        assert observer.call_args.kwargs == {'observe': True}
        assert observer.call_args.args[0]['start_camera'] and observer.call_args.args[0]['capture_pnp']
        argv[argv.index('observe')] = 'real'
        with pytest.raises(SystemExit):
            run.main()


def test_record_replay_keeps_misses_and_metadata(tmp_path, renderer):
    from scripts.task.visual_servo.pnp_capture import Recorder, frames, compare
    rec = Recorder(tmp_path)
    rgb = cv2.cvtColor(render(renderer, square()), cv2.COLOR_GRAY2RGB)
    try:
        for i in range(3):
            rec.add(10**9+i*33000000, 10**9+i*33000000, rgb if i != 1 else np.zeros_like(rgb),
                    CAM, dict(actual_exposure=4100, gain_level=32, frame_number=i))
    finally:
        rec.close()
    rows = list(frames(rec.path))
    assert len(rows) == 3 and rows[0][1] is rows[2][1]
    np.testing.assert_array_equal(rgb[:, :, 0], rows[0][2])
    out = tmp_path/'report'
    result = compare(rows, out, TAG)['full']
    assert result['causes'] == {'ok': 2, 'no_id': 1}
    assert result['actual_exposure_p50_p95'] == [4100., 4100.]
    assert result['max_interval_ms'] == 66.
    assert len((out/'diagnostics.jsonl').read_text().splitlines()) == 15


def test_camera_session_owns_only_its_child(tmp_path):
    from scripts.task.visual_servo import pnp_capture as capture
    node = Mock(raw_topic='/camera/color/image_raw')
    node.recorder.path = tmp_path
    node.count_publishers.return_value = 0
    with (patch('rclpy.spin_once'), patch.object(capture.time, 'monotonic', side_effect=[1., 1.5, 2., 2.1]),
          patch.object(capture.subprocess, 'Popen') as spawn, patch.object(capture.os, 'killpg') as kill):
        spawn.return_value.poll.return_value = None
        with pytest.raises(KeyboardInterrupt), capture.camera_session(node, True):
            raise KeyboardInterrupt
        assert spawn.call_args.kwargs['start_new_session']
        assert '--color-only' in spawn.call_args.args[0]
        kill.assert_called_once_with(spawn.return_value.pid, capture.signal.SIGINT)
        spawn.return_value.wait.assert_called_once()
    node.count_publishers.return_value = 1
    with (patch('rclpy.spin_once'), patch.object(capture.subprocess, 'Popen') as spawn,
          pytest.raises(RuntimeError, match='已有相机'), capture.camera_session(node, True)):
        pass
    spawn.assert_not_called()


def test_recovery_requires_fresh_decode_and_same_lens(renderer):
    from scripts.task.visual_servo.pnp import recover_id
    image = render(renderer, square())
    detector = fit()
    detector.detect(image, CAM, 1.)
    previous = detector.last_image
    assert recover_id(image, detector.read, previous, 1.033, CAM)[0][0] == TAG
    for read, stamp, lens in [(lambda _: [], 1.03, CAM), (detector.read, 1.3, CAM),
                               (detector.read, 1.03, d405()), (lambda _: [(0, None)], 1.03, CAM)]:
        assert not recover_id(image, read, previous, stamp, lens)
    detector.reset()
    assert detector.last_image is None


def test_guarded_subpixel_candidate_requires_recent_reference(renderer):
    gray = render(renderer, square())
    detector = fit()

    def poor_border(*args, diagnostics, **kwargs):
        diagnostics.update(reason='border_support', min_side_px=64., support=[.72]*4, contrast=[100.]*4)

    with patch.object(aruco, 'refine_border', side_effect=poor_border):
        assert not detector.detect(gray, CAM, 1.)[1]
    assert detector.detect(gray, CAM, 1.033)[1]
    with patch.object(aruco, 'refine_border', side_effect=poor_border):
        assert detector.detect(gray, CAM, 1.066)[1]
        assert detector.diagnostics['corners'] == 'subpixel'
        assert not detector.detect(gray, CAM, 1.30)[1]


def test_hd_lens_is_simulation_only():
    assert (d405(hd=True).width, d405(hd=True).height) == (1280, 720)
    cfg = dict(settings(CONFIG/'pnp_real.yaml'), sim_pnp_hd=True)
    with pytest.raises(ValueError, match='高清'):
        validate_control_mode(cfg, 'real', True)


def test_camera_window_waits_for_space_and_keeps_rgb(monkeypatch, renderer):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from scripts.task.visual_servo.pnp_window import CaptureWindow, Qt
    from PyQt5.QtTest import QTest
    import time
    view = CaptureWindow()
    try:
        rgb = cv2.cvtColor(render(renderer, square(key=300)), cv2.COLOR_GRAY2RGB)
        reference = rgb.copy()
        view.display(rgb, {'actual_exposure': 8000}, None, 0)
        assert not view.armed and not view.image.pixmap().isNull()
        assert '300' in view.status.text() and '8.0 ms' in view.status.text()
        QTest.keyClick(view.window, Qt.Key_Space)
        assert view.alive() and view.armed
        view.last = 0.
        view.display(rgb, {}, time.monotonic()-9., 270)
        assert '左右平移' in view.title.text()
        np.testing.assert_array_equal(rgb, reference)
        QTest.keyClick(view.window, Qt.Key_Escape)
        assert not view.alive()
    finally:
        view.close()


def test_noise_does_not_obscure_single_large_id_but_duplicates_still_rejected(renderer):
    gray = render(renderer, square())
    detector = fit()
    uv = detector.read(gray)[0][1]
    tiny = uv*.12
    detector.read = Mock(return_value=[(TAG, uv), (0, tiny)])
    assert TAG in detector.detect(gray, CAM, 1.)[1]
    assert detector.diagnostics['undersized_ids'] == [0]
    detector.read = Mock(return_value=[(TAG, uv), (TAG, tiny)])
    assert not detector.detect(gray, CAM, 1.033)[1]
    assert detector.diagnostics['reason'] == 'multiple_ids'


def test_locked_pnp_excludes_only_unusable_distractors(renderer):
    gray = render(renderer, square(key=300))
    detector = fit()
    uv = detector.read(gray)[0][1]
    # D405 capture 20261216_175659_539449, index 429. Perimeter > 144, one side < 36.
    narrow = np.float32([[124.5, 378.4], [153., 363.], [112.3, 425.6], [109.3, 402.4]])
    assert cv2.arcLength(narrow, True) > 144
    detector.read = Mock(return_value=[(0, narrow), (300, uv)])
    assert not detector.detect(gray, CAM, 1.)[1]
    assert not detector.detect(gray, CAM, 1.03, locked=0)[1]
    quads, accepted = detector.detect(gray, CAM, 1.06, locked=300)
    assert [k for k, _ in quads] == list(accepted) == [300]
    assert detector.diagnostics['raw_ids'] == [0, 300]
    assert detector.diagnostics['undersized_ids'] == [0]
    assert detector.diagnostics['raw_min_side_px'][0] == pytest.approx(23.4, abs=.1)
    # A short duplicate, plausible second marker, missing target and bad target must still fail.
    for other in [(300, narrow), (0, np.float32([[10, 10], [46, 10], [46, 46], [10, 46]]))]:
        detector.read.return_value = [(300, uv), other]
        assert not detector.detect(gray, CAM, 1.09, locked=300)[1]
        assert detector.diagnostics['reason'] == 'multiple_ids'
    detector.read.return_value = [(0, narrow)]
    assert not detector.detect(gray, CAM, 1.12, locked=300)[1]
    detector.read.return_value = [(0, narrow), (300, uv)]
    assert not detector.detect(np.zeros_like(gray), CAM, 1.15, locked=300)[1]
    assert detector.diagnostics['reason'] == 'border_support'


def test_failed_pnp_reports_depth_without_accepting_distant_board():
    diag = {}
    with pytest.raises(ValueError):
        solve_square(CAM, square(center=(0., .01, .65))[2], SIZE, TAG, 1., diagnostics=diag)
    assert any(r['reason'] == 'depth' and r['z_m'] == pytest.approx(.65)
               for r in diag['pose_rejections'])
    json.dumps(diag, allow_nan=False)


def test_real_movej_filters_only_separate_failed_borders_with_recent_lock(renderer):
    gray = render(renderer, square(key=300))
    detector = aruco.SquareDetector(OPTIONS, fit_edges=True, pnp_solver='ippe_lm', verify_clutter=True)
    target = detector.read(gray)[0]
    other = (0, np.float32([[20, 20], [110, 20], [110, 110], [20, 110]]))
    detector.read = Mock(return_value=[other, target])
    assert not detector.detect(gray, CAM, 1., locked=300)[1]

    def seed():
        detector.reset()
        detector.read.return_value = [target]
        return detector.detect(gray, CAM, 1.)[1][300][0]

    prior = seed()
    for i, distractors in enumerate([[other], [other, other]], 1):
        detector.read.return_value = [*distractors, target]
        quads, valid = detector.detect(gray, CAM, 1.+i/30, locked=300)
        assert list(valid) == [300] and len(quads) == 1
        np.testing.assert_allclose(valid[300][0].center, prior.center, atol=1.e-8)
        assert len(detector.diagnostics['rejected_clutter']) == i
    for lock, stamp, distractor in [(None, 1.03, other), (300, 1.12, other),
                                    (300, 1.03, target), (300, 1.03, (0, target[1]))]:
        seed()
        detector.read.return_value = [target, distractor]
        assert not detector.detect(gray, CAM, stamp, locked=lock)[1]
    seed()
    jump = render(renderer, square(center=(.035, .025, .22), key=300))
    detector.read.return_value = [fit().read(jump)[0], other]
    quads, valid = detector.detect(jump, CAM, 1.033, locked=300)
    assert not valid and len(quads) == 2 and detector.diagnostics['reason'] == 'locked_continuity'


def test_real_movej_keeps_valid_second_print_ambiguous(renderer):
    marker = square((-.062, 0., .22), key=300)
    detector = aruco.SquareDetector(OPTIONS, fit_edges=True, pnp_solver='ippe_lm', verify_clutter=True)
    assert 300 in detector.detect(render(renderer, marker), CAM, 1.)[1]
    gray = render(renderer, marker, square((.065, .016, .24), key=0))
    hits, valid = detector.detect(gray, CAM, 1.033, locked=300)
    assert len(hits) == 2 and not valid and detector.diagnostics['reason'] == 'multiple_ids'
    assert detector.diagnostics['clutter_conflict'] == dict(id=0, reason='second_border')


def test_close_vote_uses_two_recent_normals_only():
    a = solve_square(CAM, square()[2], SIZE, TAG, 1.)
    def tilted(deg, t):
        return replace(a, stamp=t, normal=Rotation.from_euler('x', deg, degrees=True).apply(a.normal))
    second = tilted(4., 1.)
    previous = tilted(1.6, .965)
    with pytest.raises(ValueError):
        select_pose([a, second], previous)
    assert select_pose([a, second], previous, tilted(3.2, .93)) is a
    with pytest.raises(ValueError):
        select_pose([a, second], previous, tilted(3.2, .75))


def test_short_exposure_is_a_separate_capture_profile():
    short = yaml.safe_load((CONFIG/'camera_pnp_short.yaml').read_text())
    auto = yaml.safe_load((CONFIG/'camera_pnp.yaml').read_text())
    assert short['depth_module.enable_auto_exposure'] is False
    assert short['depth_module.exposure'] == 8000
    assert not any('exposure' in key or 'gain' in key for key in auto)
    assert all('depth_module.color_profile' not in cfg for cfg in (short, auto))


def test_frame_diagnostics_keep_exposure_and_reason():
    from io import StringIO
    from scripts.task.visual_servo.aruco_detector import ArucoSource
    stream = StringIO()
    node = SimpleNamespace(diagnostic_log=stream, frame_metadata=dict(actual_exposure=31979, gain_level=0))
    ArucoSource.log_frame(node, 123456789, CAM, 19000000, 3.5, dict(reason='border_fit', ids=[300]))
    row = json.loads(stream.getvalue())
    assert row['exposure_us'] == 31979 and row['gain'] == 0
    assert row['reason'] == 'border_fit' and row['age_ms'] == 19 and row['stamp_ns'] == 123456789


def test_hd_blurry_edge_refit_has_current_image_evidence():
    from tests.visual_pnp_frontend import synthetic
    row, lens, image = next(synthetic({147}))
    detector = fit()
    _, valid = detector.detect(image, lens, row['stamp_ns']*1e-9)
    assert 'refit' in detector.diagnostics
    b = valid[300][0]
    assert np.linalg.norm(1000*(b.center+.15*b.normal)-row['truth_mm']) < .5


@pytest.mark.parametrize('executor', ['mit', 'movej'])
@pytest.mark.parametrize('legacy', [False, True])
def test_sim_without_calibration(executor, legacy):
    from scripts.task.visual_servo import run
    argv = ['run.py', '--mode', 'sim', '--config', str(CONFIG/'pnp_slow_sim.yaml'),
            '--effector-type', 'd405_connector', '--sim-input', 'image', '--velocity-servo',
            '--predictive', '--executor', executor]
    if legacy:
        argv.extend(['--handeye-dir', '/missing/handeye', '--tcp-file', '/missing/tcp.yaml'])
    with (patch('sys.argv', argv), patch.object(run, 'calibration', side_effect=AssertionError),
          patch('scripts.tools.tcp_calibration.session.profile_from_file', side_effect=AssertionError),
          patch('scripts.task.servo_tracking.run.main', return_value=0) as launch):
        assert run.main() == 0
        opts = launch.call_args.kwargs['visual']
        assert 'handeye_dir' not in opts and 'visual_tcp_file' not in opts
        assert opts['visual_executor'] == executor


@pytest.mark.parametrize('case', ['combined', 'sweep'])
@pytest.mark.parametrize('speed', [50., 100., 150.])
def test_requested_speed_is_board_centre_peak_not_standoff(case, speed, tmp_path):
    path = tmp_path/'speed.yaml'
    path.write_text(yaml.safe_dump(dict(profile('rgb', case), sim_target_speed_mm_s=speed,
                                        sim_movej_preview=True, sim_movej_axis_limits=True)))
    cfg = settings(path)
    validate_control_mode(cfg, 'sim', True)
    for mode in ('real', 'live-sim'):
        with pytest.raises(ValueError):
            validate_control_mode(cfg, mode, True)
    shape = sim_trajectory.load()['profiles'][case]
    rate = cfg['sim_target_rate']
    # A full 8 s of phase returns all three axes to a zero crossing.
    t = (8.+shape['ramp_s']/2.)/rate
    before, after = [sim_trajectory.offset_at((t+dt)*rate, shape) for dt in (-.0001, .0001)]
    assert 1000*np.linalg.norm(after[:3, 3]-before[:3, 3])/.0002 == pytest.approx(speed)
    with pytest.raises(ValueError):
        validate_control_mode(dict(cfg, sim_movej_preview=False), 'sim', True)


@pytest.mark.parametrize('change', [dict(sim_target_speed_mm_s=49.), dict(sim_target_speed_mm_s=150.1),
                                    dict(sim_target_speed_mm_s=float('nan')), dict(sim_target_rate=.2),
                                    dict(sim_scenario='translate')])
def test_board_speed_requires_a_supported_motion_and_single_clock(change, tmp_path):
    data = dict(profile('rgb', 'combined'), sim_target_speed_mm_s=100.)
    data.update(change)
    path = tmp_path/'speed.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        settings(path)


def test_high_speed_interactive_launcher(tmp_path):
    from scripts.task.visual_servo import run
    argv = ['run.py', '--mode', 'sim', '--config', str(CONFIG/'pnp_sim.yaml'),
            '--effector-type', 'd405_connector', '--sim-input', 'image', '--velocity-servo',
            '--predictive', '--executor', 'movej', '--sim-path', 'sweep', '--target-speed-mm-s', '150']
    with (patch('sys.argv', argv), patch.object(run, 'ROOT', tmp_path),
          patch('scripts.task.servo_tracking.run.main', return_value=0) as launch):
        assert run.main() == 0
        cfg = settings(launch.call_args.kwargs['visual']['visual_config'])
        assert cfg['sim_movej_axis_limits'] and cfg['sim_movej_preview']
        assert cfg['default_speed_scale'] == 1. and cfg['sim_target_speed_mm_s'] == 150.
        assert cfg['sim_scenario'] == 'sweep'


def test_joint_limit_experiment_uses_local_config_copies(tmp_path):
    from tests.visual_pnp_batch import sim_joint_limits
    config = profile('rgb', 'combined')
    original = Path(config['servo_config'])
    control = CONFIG/'control_velocity.yaml'
    before = original.read_bytes(), control.read_bytes()
    path = tmp_path/'case.yaml'
    sim_joint_limits(config, path, 12., 180.)
    path.write_text(yaml.safe_dump(config))
    loaded = settings(path)
    for key, source, field, value in [('servo_config', original, 'joint_acceleration', 12.),
                                      ('sim_velocity_config', control, 'joint_jerk_limit', 180.)]:
        local = Path(loaded[key])
        assert local.parent == tmp_path
        assert yaml.safe_load(local.read_text()) == {**yaml.safe_load(source.read_text()), field: value}
    assert before == (original.read_bytes(), control.read_bytes())
    with pytest.raises(ValueError):
        validate_control_mode(loaded, 'real', True)


def test_motion_preview_requires_mock_movej_axis_mode(tmp_path):
    path = tmp_path/'preview.yaml'
    path.write_text(yaml.safe_dump(dict(profile('rgb', 'combined'), sim_target_speed_mm_s=150.,
        sim_movej_preview=True, sim_movej_axis_limits=True, sim_motion_preview=True, tracking_executor='movej')))
    cfg = settings(path)
    validate_control_mode(cfg, 'sim', True)
    for mode in ('real', 'live-sim'):
        with pytest.raises(ValueError, match='运动预测'):
            validate_control_mode(cfg, mode, True)
    for changes in (dict(tracking_executor='mit'), dict(sim_movej_axis_limits=False), dict(sim_motion_preview=1)):
        with pytest.raises(ValueError, match='运动预测'):
            validate_control_mode(dict(cfg, **changes), 'sim', True)


def test_motion_preview_cli_uses_movej_and_private_limits(tmp_path):
    from scripts.task.visual_servo import run
    argv = ['run.py', '--mode', 'sim', '--config', str(CONFIG/'pnp_sim.yaml'),
            '--effector-type', 'd405_connector', '--sim-input', 'image', '--velocity-servo',
            '--predictive', '--executor', 'movej', '--motion-preview', '--target-speed-mm-s', '150']
    with (patch('sys.argv', argv), patch.object(run, 'ROOT', tmp_path),
          patch('scripts.task.servo_tracking.run.main', return_value=0) as launch):
        assert run.main() == 0
        cfg = settings(launch.call_args.kwargs['visual']['visual_config'])
        assert cfg['sim_motion_preview'] and cfg['sim_scenario'] == 'combined'
        assert yaml.safe_load(Path(cfg['servo_config']).read_text())['joint_acceleration'] == 12.
        assert yaml.safe_load(Path(cfg['sim_velocity_config']).read_text())['joint_jerk_limit'] == 180.
        argv[argv.index('movej')] = 'mit'
        with pytest.raises(SystemExit):
            run.main()
        launch.assert_called_once()
