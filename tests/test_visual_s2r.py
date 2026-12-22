"""Offline tests. No driver, ROS graph or physical devices."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from scripts.task.visual_servo.geometry import DepthTrend, settings, validate_control_mode
from scripts.task.visual_servo.scene import demo_offset
from scripts.task.visual_servo.sim_replay import JointResponse, SensorReplay, validate
from tests.visual_s2r import CASES, CONFIG, profile


def test_simulation_isolation_and_shared_controller():
    real = settings(CONFIG/'combined_qp_real.yaml')
    sim = settings(CONFIG/'sim_realistic.yaml')
    ideal = settings(CONFIG/'combined_qp_sim.yaml')
    validate_control_mode(real, 'real', True)
    validate_control_mode(sim, 'sim', True)
    for mode in ('real', 'live-sim'):
        with pytest.raises(ValueError):
            validate_control_mode(sim, mode, True)
        with pytest.raises(ValueError):
            validate_control_mode(dict(real, sim_replay={}), mode, True)
    assert real['default_speed_scale'] == .1 and 'sim_replay' not in real
    assert 'sim_replay' not in ideal and not real.get('square_motion')
    candidate = settings(CONFIG/'low_latency_real.yaml')
    validate_control_mode(candidate, 'real', True)
    assert real['joint_filter'] == 'boxcar'
    assert candidate['joint_filter'] == sim['joint_filter'] == 'bounded'
    assert dict(candidate, joint_filter='boxcar') == real
    assert 'depth_trend' not in real
    with pytest.raises(ValueError):
        validate_control_mode(dict(real, depth_trend=True), 'real', True)
    with pytest.raises(ValueError):
        validate_control_mode(dict(real, joint_filter='off'), 'real', True)
    with pytest.raises(ValueError):
        validate_control_mode(dict(real, square_motion=True), 'real', True)
    assert sim['tracking_response_s'] == real['tracking_response_s']
    for k in ('distance_m', 'angular_speed_deg_s', 'linear_speed_mps', 'workspace_min_m',
              'max_age_s', 'stationary_position_m', 'j4_brake_reserve_deg', 'view_margin_px'):
        assert real[k] == sim[k] == ideal[k]


@pytest.mark.parametrize('case', CASES)
def test_profile_paths_and_trajectory(case, tmp_path):
    path = tmp_path/'trial.yaml'
    path.write_text(yaml.safe_dump(profile(case)))
    config = settings(path)
    validate_control_mode(config, 'sim', True)
    assert not config.get('tcp_file')
    name = config['sim_scenario']
    start, moved = [demo_offset(t, dynamic=True, scenario=name) for t in (0., 2.)]
    for pose in (start, moved):
        assert np.isfinite(pose).all()
        np.testing.assert_allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-12)
    if case in ('still', 'micro', 'translate', 'tilt', 'reversal'):
        assert name == case
        np.testing.assert_allclose(start, np.eye(4), atol=1e-12)
        assert np.allclose(start, moved) == (case == 'still')
    if case == 'tilt':
        np.testing.assert_allclose(moved[:3, 3], 0.)
    if case == 'micro':
        assert 0 < np.linalg.norm(moved[:3, 3]) <= .004


@pytest.mark.parametrize('change', [
    dict(joint_extra_ms=[1]*5), dict(joint_extra_ms=[-1]*6), dict(depth_holes=1.),
    dict(seed=True), dict(rgb_depth_skew_ms=np.inf), dict(noise_scale=np.nan), dict(extra=1)])
def test_bad_perturbations_rejected(change):
    with pytest.raises(ValueError):
        validate(dict(profile('stress')['sim_replay'], **change))


def test_replay_is_seeded_and_never_mutates_truth():
    cfg = profile('stress')['sim_replay']
    a, b = SensorReplay(cfg), SensorReplay(cfg)
    pose = np.eye(4)
    origin = pose.copy()
    for i in range(50):
        rgb, depth, ready, dropped = a.capture(i/30, pose)
        other = b.capture(i/30, pose)
        np.testing.assert_allclose(rgb, other[0])
        np.testing.assert_allclose(depth, other[1])
        np.testing.assert_allclose(rgb[:3, :3], pose[:3, :3])
        assert ready == other[2] and ready >= i/30 and dropped == other[3]
        x, y = np.full((80, 80), .15103), np.full((80, 80), .15103)
        a.degrade(x)
        b.degrade(y)
        np.testing.assert_array_equal(x, y)
        assert np.any(x == 0.)
    np.testing.assert_array_equal(pose, origin)


def test_queue_discards_superseded_frames_and_preserves_future():
    replay = SensorReplay(profile('combined')['sim_replay'])
    replay.pending.extend([(1.2, 1), (1.1, 2), (1.4, 3)])
    assert replay.pop_ready(1.) is None
    assert replay.pop_ready(1.1) == 2
    assert replay.pop_ready(1.3) is None
    assert replay.pop_ready(1.4) == 3


def test_incremental_lag_interpolates_then_resets_on_feedback_gap():
    delay = np.array([0., 2.5, 5., 10., 15., 20.])
    model = JointResponse(delay)
    for t in np.arange(0., .1, .005):
        y = model.sample(t, np.full(6, t))
        np.testing.assert_allclose(y, np.maximum(0., t-delay*.001), atol=1e-10)
    np.testing.assert_allclose(model.sample(.8, np.ones(6)), 1.)


def test_depth_fit_requires_observed_scatter_and_fresh_evidence():
    model = DepthTrend()
    raw = SimpleNamespace(center=np.zeros(3), normal=np.array([0., 0., 1.]))
    for i in range(25):
        assert model.update(i/30, raw) is None
    for i in range(25, 60):
        raw.normal = np.array([(-1)**i*.04, 0., np.sqrt(1.-.04**2)])
        estimate = model.update(i/30, raw)
    assert np.isclose(np.linalg.norm(estimate), 1.)
    assert np.linalg.norm(model.rates[3]) <= .45
    assert model.update(3., raw) is None and model.rates is None


def test_scattered_static_uses_one_plane_and_releases_on_translation():
    from scripts.task.visual_servo.geometry import Goal, StillBoard
    from scipy.spatial.transform import Rotation

    cfg = settings(CONFIG/'sim_realistic.yaml')
    gate = StillBoard(cfg)
    goal = Goal(np.array([0., 0., -.15, 0., 0., 0., 1.]), np.zeros(3),
                np.zeros(3), np.array([0., 0., 1.]), 0., True, False, 1.)
    for i in range(13):
        normal = Rotation.from_rotvec([.01+(-1)**i*.04, 0., 0.]).apply(goal.normal)
        raw = SimpleNamespace(center=np.array([.0003*(-1)**i, 0., 0.]), normal=normal)
        held = gate.update(i/30, raw, goal)
    assert gate.anchor is not None
    axis = Rotation.from_quat(held.pose[3:]).as_matrix()[:, 2]
    np.testing.assert_allclose(axis, held.normal, atol=1e-10)
    np.testing.assert_allclose(held.pose[:3]+.15*axis, held.center, atol=1e-10)
    raw.center = np.array([.01, 0., 0.])
    assert gate.update(13/30, raw, goal) is goal and gate.anchor is None


def test_discontinuity_cannot_reuse_trend():
    trend = DepthTrend()
    raw = SimpleNamespace(center=np.zeros(3), normal=np.array([0., 0., 1.]))
    for i in range(15):
        raw.normal = np.array([(-1)**i*.04, 0., np.sqrt(1.-.04**2)])
        trend.update(i/30, raw)
    assert trend.last is not None
    raw.center = np.array([.03, 0., 0.])
    assert trend.update(.5, raw) is None
    assert trend.last is None and trend.rates is None
    raw.normal = None
    assert trend.update(.53, raw) is None and not trend.samples


def test_matching_trajectory_for_all_controllers(monkeypatch):
    from scripts.task.visual_servo import sim_trajectory as paths
    config = yaml.safe_load(paths.CONFIG.read_text())
    config['profiles']['custom'] = dict(loop=False, keyframes=[[0]*7, [12, 20, 0, 0, 0, 0, 0]])
    config['active'] = 'custom'
    monkeypatch.setattr(paths, 'load', lambda: config)
    for case in ('ideal', 'delay', 'baseline', 'combined', 'stress'):
        assert profile(case)['sim_scenario'] == 'custom'
    for case in CASES:
        assert profile(case, 'circle')['sim_scenario'] == 'circle'
    assert paths.trial_duration(config['profiles']['custom'], 2) == 24
    assert paths.trial_duration(config['profiles']['combined'], 1) == 8
    with pytest.raises(ValueError):
        profile('ideal', 'missing')


def test_noisy_normal_is_independent_of_center_motion():
    model = DepthTrend()
    for i in range(60):
        raw = SimpleNamespace(center=np.array([i*.0008, 0., 0.]),
                              normal=np.array([(-1)**i*.045, 0., np.sqrt(1.-.045**2)]))
        axis = model.update(i/30, raw)
    center, speed, _, slope, bend = model.rates
    np.testing.assert_allclose(speed, [.024, 0., 0.], atol=1e-6)
    np.testing.assert_allclose(slope, 0., atol=1e-8)
    np.testing.assert_allclose(bend, 0., atol=1e-8)
    assert abs(axis[0]) < .005


@pytest.mark.parametrize('motion', ['drift', 'tilt'])
def test_lock_rejects_single_plane_spike_but_releases_on_sustained_motion(motion):
    from scripts.task.visual_servo.geometry import Goal, StillBoard
    from scipy.spatial.transform import Rotation

    gate = StillBoard(settings(CONFIG/'sim_realistic.yaml'))
    goal = Goal(np.array([0., 0., -.15, 0., 0., 0., 1.]), np.zeros(3),
                np.zeros(3), np.array([0., 0., 1.]), 0., True, False, 1.)

    def observe(i, x, tilt):
        raw = SimpleNamespace(center=np.array([x, 0., 0.]),
                              normal=Rotation.from_rotvec([tilt, 0., 0.]).apply(goal.normal))
        return gate.update(i/30, raw, goal)

    for i in range(13):
        held = observe(i, 0., (-1)**i*.04)
    assert gate.hold_scattered
    np.testing.assert_array_equal(observe(13, 0., .14).pose, held.pose)
    for j in range(1, 35):
        observe(13+j, .0001*j if motion == 'drift' else 0., .004*j if motion == 'tilt' else 0.)
        if gate.anchor is None:
            break
    assert gate.anchor is None


def test_noisy_sustained_tilt_tracks_direction():
    from scipy.spatial.transform import Rotation
    trend = DepthTrend()
    for i in range(45):
        angle = .19*i/30 + .025*(-1)**i
        raw = SimpleNamespace(center=np.zeros(3),
                              normal=Rotation.from_rotvec([angle, 0., 0.]).apply([0., 0., 1.]))
        normal = trend.update(i/30, raw)
    assert normal[1] < -.2
    assert trend.rates[3][1] < -.1


def test_scatter_never_combines_ids_or_restarts_or_gaps():
    from scripts.task.visual_servo.response_report import hold_scatter
    samples = [dict(stamp=i*.04, board_still=True, generation=0, target_id=400,
                    tcp_m=[.001*(-1)**i, 0., 0.]) for i in range(16)]
    report = hold_scatter(samples)
    assert len(report) == 1 and report[0]['tcp_scatter_mm'] == pytest.approx(1.)
    for change in (dict(generation=1), dict(target_id=200), dict(board_still=False), dict(stamp=2.)):
        assert not hold_scatter(samples[:8]+[dict(samples[8], **change)]+samples[9:])


def test_settled_scatter_excludes_approach_and_never_bridges_motion():
    from scripts.task.visual_servo.response_report import settled_feedback
    rows = [dict(guard='running', active=True, servo_code=0, feedforward_state='stationary_hold',
                 command_stamp=i*.01, feedback_stamp=i*.01, jog_rad_s=[0.]*6,
                 feedback_tcp_pose=[.04 if i < 15 else 0., 0., 0.]) for i in range(44)]
    report = settled_feedback(rows)
    assert len(report) == 1 and report[0]['tcp_scatter_mm'] == 0.
    rows[20]['jog_rad_s'][0] = .01
    assert not settled_feedback(rows)


def test_averaged_lock_cannot_jump_past_exposure_rate():
    from scripts.task.visual_servo.geometry import Goal, approved_step_jump, approach_locked_plane
    from scipy.spatial.transform import Rotation

    cfg = settings(CONFIG/'sim_realistic.yaml')

    def plane(deg):
        rotation = Rotation.from_euler('x', deg, degrees=True)
        axis = rotation.as_matrix()[:, 2]
        return Goal(np.r_[-.15*axis, rotation.as_quat()], np.zeros(3), np.zeros(3),
                    axis, 0., True, False, 1.)

    old, lock = plane(0), plane(3.)
    assert approved_step_jump(old.pose, lock.pose, 1/30, cfg)
    for _ in range(5):
        current = approach_locked_plane(old, lock, 1/30, cfg)
        assert not approved_step_jump(old.pose, current.pose, 1/30, cfg)
        np.testing.assert_allclose(current.pose[:3]+.15*current.normal, current.center, atol=1e-12)
        old = current
    assert old is lock


def test_joint_braking_preserves_direction_and_reserves_both_budgets():
    from scripts.task.visual_servo.exposure_control import coordinated_brake
    reference = np.array([.01, 0., 0., 0., .05, 0.])
    error = np.array([.03, 0., 0., 0., .15, 0.])
    budgets = (.25, .55)
    cmd = coordinated_brake(reference, reference, error, budgets, .065)
    delta = cmd-reference
    np.testing.assert_allclose(delta[0]/(.03*5), delta[4]/(.15*4))
    for part, budget in zip((slice(0, 3), slice(3, 6)), budgets):
        speed = np.linalg.norm(delta[part])
        assert 0 < speed <= .12*budget+1e-12
        assert speed*.065+speed**2/(2*budget) <= np.linalg.norm(error[part])
    np.testing.assert_allclose(coordinated_brake(reference, reference, np.zeros(6), budgets, .065), reference)


def test_three_mm_acceptance_rejects_interrupts_and_large_peaks():
    from tests.visual_acceptance import meets_three_mm
    row = dict(scenario='reversal', coverage=True, normal_pass=True, solved_ticks=720,
               solver_p99_ms=1.4, peak_roll_deg=4., solver_brakes=0, invalid_ticks=0,
               missing_solver_ticks=0, servo_protection_ticks=0, joint_limited_ticks=0,
               interrupted_ticks=0, position_max_mm=3., position_p95_mm=2., position_rms_mm=1.,
               turn_overshoot_mm=2.)
    assert meets_three_mm(row)
    for key, bad in [('invalid_ticks', 1), ('coverage', False), ('position_max_mm', 3.01),
                     ('turn_overshoot_mm', 3.01), ('position_rms_mm', np.nan), ('solver_brakes', 1)]:
        assert not meets_three_mm(dict(row, **{key: bad}))
    assert not meets_three_mm(dict(row, scenario='still'))


def test_joint_braking_reserves_acceleration_for_turning_reference():
    from scripts.task.visual_servo.exposure_control import coordinated_brake

    reference = np.array([.02, 0., 0., 0., .06, 0.])
    error = np.array([.01, 0., 0., 0., .04, 0.])
    budgets = (.25, .55)
    nominal = coordinated_brake(reference, reference, error, budgets, .065)
    for index, budget in [(0, budgets[0]), (4, budgets[1])]:
        acceleration = np.zeros(6)
        acceleration[index] = -.9*budget
        cmd = coordinated_brake(reference, reference, error, budgets, .065, acceleration)
        assert reference[0] < cmd[0] < nominal[0]
        np.testing.assert_allclose((cmd-reference)[0]/.05, (cmd-reference)[4]/.16)
        acceleration[index] = -budget
        np.testing.assert_allclose(
            coordinated_brake(reference, reference, error, budgets, .065, acceleration), reference)


def test_relative_motion_brakes_before_position_crossing():
    from scripts.task.visual_servo.exposure_control import coordinated_brake

    error = np.array([.001, 0., 0., 0., 0., 0.])
    actual = np.array([.04, 0., 0., 0., 0., 0.])
    cmd = coordinated_brake(np.zeros(6), actual, error, (.25, .55), .065)
    assert cmd[0] < 0.


def test_exposure_errors_compare_same_time_without_extrapolation(tmp_path):
    import json
    from tests.visual_s2r import exposure_errors

    (tmp_path/'demo_reference.json').write_text(json.dumps({'epoch': 100.}))
    (tmp_path/'demo_error.csv').write_text('t,mm,deg,x,y,z\n0,0,0,0,0,0\n1,0,0,.01,0,0\n')
    sample = dict(event='tracking_sample', target_m=[.009, 0., 0.],
                  control_target_m=[.005, 0., 0.], tcp_m=[.004, 0., 0.])
    (tmp_path/'tracking.jsonl').write_text(''.join(
        json.dumps(dict(sample, stamp=t))+'\n' for t in (99., 100.5, 102.)))
    stats = exposure_errors(tmp_path)
    assert stats['frames'] == 1
    assert stats['raw']['peak_mm'] == pytest.approx(4.)
    assert stats['estimate']['p95_mm'] == pytest.approx(0.)
    assert stats['feedback']['peak_mm'] == pytest.approx(1.)


def test_stationary_refinement_preserves_release_anchor_and_standoff():
    from scripts.task.visual_servo.geometry import Goal, StillBoard
    from scipy.spatial.transform import Rotation

    gate = StillBoard(settings(CONFIG/'sim_realistic.yaml'))
    goal = Goal(np.array([0., 0., -.15, 0., 0., 0., 1.]), np.zeros(3),
                np.zeros(3), np.array([0., 0., 1.]), 0., True, False, 1.)
    for i in range(75):
        tilt = (.018 if i < 13 else 0.) + .04*(-1)**i
        raw = SimpleNamespace(center=np.zeros(3),
                              normal=Rotation.from_rotvec([tilt, 0., 0.]).apply(goal.normal))
        held = gate.update(i/30, raw, goal)
        if i == 12:
            initial = held
        if i == 59:
            refined = held
    assert abs(refined.normal[1]) < abs(initial.normal[1])/2
    np.testing.assert_array_equal(refined.pose, held.pose)
    np.testing.assert_allclose(held.pose[:3]+.15*held.normal, held.center, atol=1e-12)
    raw.center = np.array([.01, 0., 0.])
    assert gate.update(75/30, raw, goal) is goal
    assert gate.anchor is None and not gate.lock_axes


@pytest.mark.parametrize('gain', [False, 0, -1, 17, float('nan')])
def test_reject_bad_prediction_gain(tmp_path, gain):
    cfg = profile('combined')
    path = tmp_path/'trial.yaml'
    path.write_text(yaml.safe_dump(dict(cfg, sim_prediction_gain=gain)))
    with pytest.raises(ValueError, match='sim_prediction_gain'):
        settings(path)


def test_delay_identification_requires_excitation_and_separates_feedback_age():
    from scripts.task.visual_servo.response_report import prediction_timing
    t = np.arange(0., 1., .01)
    delays = dict(J1=None,
                  J2=dict(interior_peak=False, similarity=.99, delay_ms=0),
                  J3=dict(interior_peak=True, similarity=.7, delay_ms=130),
                  J4=dict(interior_peak=True, similarity=.98, delay_ms=50),
                  J5=dict(interior_peak=True, similarity=.98, delay_ms=55))
    assert prediction_timing(delays, t, t+.021)['response_ms'] is None
    delays['J6'] = dict(interior_peak=True, similarity=.98, delay_ms=65)
    timing = prediction_timing(delays, t, t+.021)
    assert timing['response_ms'] == 55 and timing['excited_joints'] == 3
    np.testing.assert_allclose(timing['feedback_age_ms_p50_p95'], [21, 21])


def test_three_mm_gate_includes_unshifted_feedback_and_independent_probe():
    from tests.visual_acceptance import meets_three_mm
    row = dict(scenario='sweep', coverage=True, normal_pass=True, solved_ticks=720, solver_p99_ms=1.4,
               peak_roll_deg=4., solver_brakes=0, invalid_ticks=0, missing_solver_ticks=0,
               servo_protection_ticks=0, joint_limited_ticks=0, interrupted_ticks=0,
               position_max_mm=2., position_p95_mm=1., position_rms_mm=.5, turn_overshoot_mm=.1,
               feedback_position_max_mm=2.5, probe_position_max_mm=3., probe_angle_max_deg=1.,
               probe_coverage=True, probe_position_rms_mm=.6, probe_position_p95_mm=1.1)
    assert meets_three_mm(row)
    for change in (dict(probe_position_max_mm=3.01), dict(feedback_position_max_mm=3.01),
                   dict(probe_coverage=False), dict(probe_angle_max_deg=2.1)):
        assert not meets_three_mm(dict(row, **change))
