"""Offline verification of the opt-in visual joint QP. No ROS graph needed."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.joint_qp import constrained_jog
from servo_tracking.clearance import Clearance
from servo_tracking.cartesian_control import load_control_config
from scripts.task.visual_servo.constrained_control import VisualQP
from scripts.task.visual_servo.exposure_control import ExposureController
from scripts.task.visual_servo.visibility import BoardView, CornerMotion

POSE = np.r_[np.zeros(6), 1.]
ROOT = Path(__file__).resolve().parents[1]


def cfg():
    control = load_control_config(ROOT/'scripts/task/visual_servo/config/control_velocity.yaml')
    control.update(linear_acceleration=.55, angular_acceleration=np.deg2rad(65.))
    return dict(rate=100., joint_acceleration=1.5, command_timeout=.2, trajectory_horizon=.30,
                dls_rotation_weight=.25, control=control)


def test_kkt_minimizer_with_boxes_and_coupled_planes():
    rng = np.random.default_rng(456)
    for count in range(7):
        for _ in range(25):
            # Construct data for which x is the exact KKT solution, including
            # simultaneous active joints and oblique safety planes.
            matrix = rng.normal(size=(10, 6))
            x = rng.uniform(-.3, .3, 6)
            normals = rng.normal(size=(9, 6))
            caps = normals @ x+rng.uniform(.01, .2, 9)
            lo, hi = x-.1, x+.1
            hi[:count//2] = x[:count//2]
            k = count-count//2
            caps[:k] = normals[:k] @ x
            active = np.vstack((np.eye(6)[:count//2], normals[:k]))
            gradient = active.T @ rng.uniform(.1, 1., count)
            goal = matrix @ x+np.linalg.lstsq(matrix.T, gradient, rcond=None)[0]
            result, _ = constrained_jog(matrix, goal, lo, hi, normals, caps)
            np.testing.assert_allclose(result, x, atol=1e-8)


def test_duplicate_fixed_and_infeasible_constraints():
    axis = np.eye(6)[0]
    result, _ = constrained_jog(np.eye(6), np.ones(6), np.zeros(6), np.r_[0., np.ones(5)],
                                [axis, 2*axis], [0., 0.])
    assert abs(result[0]) < 1e-9
    with pytest.raises(ValueError):
        constrained_jog(np.eye(6), np.ones(6), np.zeros(6), np.ones(6), [axis], [-.02])
    with pytest.raises(ValueError):
        constrained_jog(np.eye(6), np.ones(6), np.zeros(6), np.ones(6), [axis], [np.nan])


def camera():
    info = SimpleNamespace(k=[620., 0., 320., 0., 620., 240., 0., 0., 1.],
        d=[0.]*5, distortion_model='plumb_bob', width=640, height=480)
    return BoardView(info, np.eye(4), dict(view_prediction_s=.2, view_margin_px=14.))


def square():
    return np.array([[x, y, .15] for x in (-.03, .03) for y in (-.03, .03)])


def test_moving_corner_prediction_includes_rotation_expires_and_resets():
    motion = CornerMotion()
    for t in np.arange(5)*.04:
        corners = Rotation.from_rotvec([0., 0., .2*t]).apply(square())+[.03*t, 0., 0.]
        motion.observe(t, corners)
    forecast = motion.forecast(.18, .2)
    assert not np.allclose(forecast[1][0]-corners[0], forecast[1][2]-corners[2])
    np.testing.assert_allclose((forecast[1]-corners).mean(axis=0), [.0066, 0., 0.], atol=1e-9)
    assert motion.forecast(.27, .2) is None
    motion.observe(.2, corners[::-1])
    assert motion.forecast(.2, .2) is None
    motion.reset()
    assert not motion.history


def test_view_planes_match_projection_with_tcp_lever():
    view = camera()
    view.ec[:3, 3] = [.012, -.006, .02]
    view.ec[:3, :3] = Rotation.from_rotvec([.05, .08, -.1]).as_matrix()
    v = np.array([.06, -.025, .002, .03, .1, .25])
    points = square()
    normals, bounds = view.constraints(points, np.eye(4), v)
    for axis in np.eye(6):
        test = v+axis*.00001
        gap = view.predicted_margin(points, np.eye(4), test)-view.safe_margin-.25
        assert abs(np.min(bounds-normals @ test)-gap) < 1e-6


def solve(qp, v, *, actual=POSE, clearance=None, view=None, lower=None):
    limits = np.ones(6)
    return qp.solve_visual(np.eye(6), np.array(v), actual,
        -limits if lower is None else lower, limits, (limits, limits),
        cfg(), .5, .01, None, clearance, view, None)


def test_clearance_preserves_tangential_motion_and_bounds_acceleration():
    qp = VisualQP()
    out = solve(qp, [.09, .1, 0., 0., 0., 0.], clearance=Clearance(.012, -np.eye(6)[0]))
    assert qp.metrics['state'] == 'solved'
    assert abs(out[0]) < 1e-8 and np.isclose(out[1], .015)
    qp.previous = out
    out = solve(qp, [-.05, .12, 0., 0., 0., 0.], clearance=Clearance(.012, -np.eye(6)[0]))
    assert out[0] < 0. and np.max(abs(out-qp.previous)) <= .01500001


def test_view_reoptimizes_near_edge_and_rechecks_realized_twist():
    qp = VisualQP()
    view = camera()
    corners = square()+[0., .024, 0.]
    out = solve(qp, [.03, -.1, 0., 0., 0., 0.], view=(view, corners))
    assert qp.metrics['view_limited'] and qp.metrics['state'] == 'solved'
    assert view.joint_scale(corners, POSE, out) == 1.
    assert out[0] > 0.


def test_infeasible_velocity_and_acceleration_withdraw_jog():
    qp = VisualQP()
    qp.previous[0] = -.15
    out = solve(qp, np.ones(6)*.01, lower=np.zeros(6))
    assert qp.metrics['state'] == 'brake'
    assert qp.metrics['conflict_joints'] == [1]
    bounds = qp.metrics['bounds']
    assert bounds['effective_min'][0] > bounds['effective_max'][0]
    np.testing.assert_array_equal(out, np.zeros(6))


def test_exposure_expiry_does_not_command_reverse_catchup():
    ctrl = ExposureController(cfg()['control'])
    goal = POSE.copy()
    goal[0] = -.006
    ctrl.update(goal, POSE, 1., .92, .5, measured_target_velocity=[.08, 0., 0.],
                actual_time=1., measured_target_speed_limit=.12)
    out = ctrl.update(goal, POSE, 1.04, .92, .5, measured_target_velocity=[.08, 0., 0.],
                      actual_time=1.04, measured_target_speed_limit=.12)
    assert ctrl.prediction_expired and out[0] >= 0.
    np.testing.assert_array_equal(ctrl.tracking_feedforward, np.zeros(6))
    np.testing.assert_array_equal(ctrl.desired_twist, np.zeros(6))


def test_feedback_cache_does_not_round_or_alias():
    from scripts.task.visual_servo.constrained_control import KinematicsCache
    calls = []
    def pose(q):
        calls.append(q)
        return np.r_[q, 1.]
    model = KinematicsCache(SimpleNamespace(pose=pose, jacobian=lambda q: np.diag(q)))
    q = np.zeros(6)
    model.pose(q)[0] = 1.
    assert model.pose(q)[0] == 0. and len(calls) == 1
    q[0] += 1e-11
    assert model.pose(q)[0] == 1e-11 and len(calls) == 2
    model.jacobian(q)[0, 0] = 1.
    assert model.jacobian(q)[0, 0] == 1e-11


def test_zero_departure_does_not_skip_mit_bound():
    from scripts.task.visual_servo.velocity import departure_cap
    model = SimpleNamespace(lower=-np.ones(6), upper=np.ones(6))
    q = np.zeros(6)
    limits = np.full(6, 1.2)
    assert np.isinf(departure_cap(q, model, .01, 1.5, limits))
    for index, limit in ((1, -1.), (2, 1.)):
        q = np.zeros(6)
        q[index] = limit
        assert np.isclose(departure_cap(q, model, .01, 1.5, limits), np.sqrt(.03))


def test_no_false_feedforward_from_single_outlier_or_stale_sample():
    from scripts.task.visual_servo.observation import WorkpointMotion
    from scripts.task.visual_servo.geometry import settings
    opts = settings(ROOT/'scripts/task/visual_servo/config/combined_qp_sim.yaml')
    opts['feedforward_gain'] = opts['mit_feedforward_gain']
    model = WorkpointMotion(opts, adaptive=True)
    for i in range(25):
        point = np.zeros(3)
        point[0] = .002 if i == 16 else 0.
        _, velocity = model.update(i*.04, point, point)
        np.testing.assert_array_equal(velocity, np.zeros(3))
    for i in range(25, 45):
        p = np.array([.02*(i-25)*.04, 0., 0.])
        _, velocity = model.update(i*.04, p, p)
    assert velocity[0] == pytest.approx(.02*opts['mit_feedforward_gain'])
    _, velocity = model.update(2.3, p, p)
    np.testing.assert_array_equal(velocity, np.zeros(3))
    assert model.onset is None


def test_axial_spin_does_not_consume_tilt_slew():
    ctrl = ExposureController(cfg()['control'])
    v = np.zeros(3)
    ctrl.update(POSE, POSE, 1., .96, .5, measured_target_velocity=v)
    ctrl.accept_velocity([0., 0., 0., 0., 0., .2])
    step = ctrl.update(POSE, POSE, 1.01, .98, .5, measured_target_velocity=v,
                       measured_rotation_motion=([.02, 0., 0.], v))
    assert step[3] == pytest.approx(.01*.5*np.deg2rad(65.))
    assert abs(step[5]) < 1e-10


def test_trial_disallows_unverified_solver_or_feedback(tmp_path):
    from tests.visual_acceptance import evaluate, peak_roll
    (tmp_path/'configuration.json').write_text('{"visual":{"sim_servo":"unified"}}')
    result = dict(coverage=True, joint_limited_ticks=0, position_max_mm=.8, angle_max_deg=.2,
                  solver_brakes=0, solver_p99_ms=.5, turn_overshoot_mm=.5)
    row = dict(servo_code=0, target_id=100, guard_visual_mode=True, active=True, guard='running',
               waiting=False, frozen=False, boundary='', jog_rad_s=[.1]*6, task_priority={'solver': 'joint_qp'})
    evaluate(tmp_path, result, [row], .1)
    assert result['predictive_pass']
    for change in (dict(servo_code=4), dict(servo_code=None), dict(target_id=200),
                   dict(task_priority=None), dict(task_priority={'solver': 'other'}), dict(frozen=True)):
        evaluate(tmp_path, result, [dict(row, **change)], .1)
        assert not result['predictive_pass']
    rotation = Rotation.from_euler('z', [1., 16.], degrees=True).as_quat()
    rotation[-1] *= -1.
    evaluate(tmp_path, result, [row], peak_roll(np.eye(4), rotation))
    assert result['predictive_pass'] and result['feedback_roll_deg'] == pytest.approx(16.)


def test_refine_border_rejects_degenerate_or_unreliable_edges():
    from scripts.task.visual_servo.aruco import refine_border
    image = np.zeros((240, 320), np.uint8)
    quad = np.array([[20., 30.], [180., 30.], [180., 190.], [20., 190.]])
    assert refine_border(image, quad) is quad
    image[30:190, 20:180] = 255
    found = refine_border(255-image, quad)
    np.testing.assert_allclose(found, quad-.5, atol=.07)
    edge = quad-[18., 0.]
    assert refine_border(image, edge) is edge


def test_50_percent_continuous_half_hertz_has_nonzero_error_floor():
    from tests.visual_acceptance import speed_floor
    t = np.array([1.9, 2.1])
    wave = np.sin(np.pi*t)
    target = np.column_stack((.025*wave+.15*np.sin(np.deg2rad(12)*wave), np.zeros((2, 2))))
    assert 2.42 < speed_floor(t, target, .15) < 2.45
    assert speed_floor(t, target, .30) == 0.


def test_overspeed_is_limited_without_moving_the_scored_goal():
    ctrl = ExposureController(cfg()['control'], nominal_period=.01)
    baseline = ExposureController(cfg()['control'])
    for t in np.arange(1., 1.28, .01):
        kw = dict(measured_target_velocity=[.12, 0., 0.],
                  measured_target_acceleration=[.5, 0., 0.],
                  measured_rotation_motion=([0., .48, 0.], [0., 1.3, 0.]))
        ctrl.update(POSE, POSE, t, t-.04, .5, **kw)
        baseline.update(POSE, POSE, t, t-.04, .5, **kw)
    np.testing.assert_allclose(ctrl.tracking_goal, baseline.tracking_goal)
    assert ctrl.motion_diagnostics['overload'] == 1.
    assert 0 < ctrl.tracking_feedforward[0] < baseline.tracking_feedforward[0]
    ctrl.reset()
    assert ctrl.overload == 0.


def test_depth_roi_preserves_native_pixels_and_nearest_surface():
    import cv2
    from scripts.task.visual_servo.scene import K, render_depth
    reference = np.zeros((480, 640), dtype=np.float32)
    frame = np.eye(4)
    frame[:3, :3] = Rotation.from_euler('xy', [10., -6.], degrees=True).as_matrix()
    polygons = []
    for delta, z in [(0, .20), (40, .14), (200, .18), (800, .4)]:
        pixels = np.array([[-30., 0.], [120., 70.], [80., 180.], [-22., 120.]])+delta
        frame[2, 3] = z
        polygons.append((frame.copy(), pixels))
        mask = np.zeros_like(reference, dtype=np.uint8)
        cv2.fillConvexPoly(mask, pixels.astype(np.int32), 1)
        y, x = np.nonzero(mask)
        n = frame[:3, 2]
        d = (n @ frame[:3, 3])/((x-K[0, 2])*(n[0]/K[0, 0])+(y-K[1, 2])*(n[1]/K[1, 1])+n[2])
        use = (reference[y, x] == 0) | (d < reference[y, x])
        reference[y[use], x[use]] = d[use]
    np.testing.assert_array_equal(render_depth(polygons), reference)


def test_camera_timebase_and_combined_qp_profile():
    from scripts.task.visual_servo.geometry import settings
    from scripts.task.visual_servo.scene import combined_wave
    opts = settings(ROOT/'scripts/task/visual_servo/config/combined_qp_sim.yaml')
    assert opts['sim_servo'] == 'unified' and opts['sim_start_after_ready']
    assert not opts['workpoint_feedforward'] and opts['roll_relief']
    assert opts['default_speed_scale'] == .50
    t = np.array([-1., 0., 3., 5., 16., 17.])
    np.testing.assert_allclose(combined_wave(t, .25, True), [0., 0., -1., 1., 0., 0.], atol=1e-12)


def test_repetition_requires_independent_sessions_and_final_hold(tmp_path):
    import json
    from tests.visual_repeat_audit import repeats
    dirs = []
    for i in range(5):
        directory = tmp_path/str(i)
        directory.mkdir()
        dirs.append(directory)
        info = dict(mode='sim', visual=dict(sim_servo='unified'), tcp_offset=[0.]*6)
        meta = dict(source='image', continuous=True, frequency=.5, smooth_start=True,
                    base=np.eye(4).tolist(), distance=.15)
        report = dict(predictive_pass=True, position_max_mm=.8, tilt_amplitude_deg=0.)
        for name, data in (('configuration', info), ('combined_reference', meta), ('combined', report)):
            (directory/(name+'.json')).write_text(json.dumps(data))
        (directory/'control.yaml').write_text('joint_command_mode: mit_tracking')
        (directory/'combined_reference.csv').write_text('stamp,y_m,tilt_deg\n0,0,0\n8,0,0\n')
        ticks = [dict(command_stamp=t, feedback_stamp=t, feedback_tcp_pose=POSE.tolist(),
                      guard_visual_mode=True, active=True, guard='running', servo_code=0, target_id=100,
                      waiting=False, frozen=False, boundary='', joint_constraint_scale=1.,
                      joint_bound_scale=1., speed_scale=.5) for t in np.arange(0., 8.76, .05)]
        (directory/'control_ticks.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in ticks))
    assert repeats(dirs)['repetitions_pass']
    assert not repeats([dirs[0]]*5)['repetitions_pass']
    ticks[-3]['feedback_tcp_pose'][0] = .0015
    (dirs[-1]/'control_ticks.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in ticks))
    report = repeats(dirs)
    assert not report['repetitions_pass'] and report['runs'][-1]['hold_max_mm'] == pytest.approx(1.5)


def test_movej_axis_mode_preserves_exposure_deadline_and_zero_scale():
    ctrl = ExposureController(cfg()['control'], nominal_period=.01)
    ctrl.axis_limits = ctrl.fast_preview = True
    kw = dict(measured_target_velocity=[.36, 0., 0.], measured_target_speed_limit=.12)
    cmd = ctrl.update(POSE, POSE, 1., 1., 1., actual_time=1., **kw)
    assert cmd[0] > .30
    np.testing.assert_array_equal(ctrl.update(POSE, POSE, 1.01, 1.01, 0., actual_time=1.01, **kw), np.zeros(6))
    np.testing.assert_array_equal(ctrl.update(POSE, POSE, 1.13, 1., 1., actual_time=1.13, **kw), np.zeros(6))


def test_movej_axis_mode_preserves_joint_acceleration_and_clearance():
    qp = VisualQP()
    qp.axis_limits = True
    qp.previous = np.array([0., .34, 0., 0., 0., 0.])
    out = solve(qp, [.4, .5, 0., 0., 0., 0.], clearance=Clearance(.012, -np.eye(6)[0]))
    assert qp.metrics['state'] == 'solved'
    assert abs(out[0]) < 1e-8 and np.isclose(out[1], .355)


def test_motion_preview_requires_history_and_preserves_standoff_derivative():
    from scripts.task.visual_servo.metric_motion import MotionPreview
    t = np.linspace(-.6, 0., 19)
    samples = [(s, np.array([.05*s, 0., .15, .15*np.sin(.3*s), 0., .15*np.cos(.3*s)])) for s in t]
    assert MotionPreview.fit(samples[:6], .15) is None
    assert MotionPreview.fit([(s, samples[-1][1]) for s in t], .15) is None
    preview = MotionPreview.fit(samples, .15)
    p, n, v, omega = preview.at(.12)
    assert np.linalg.norm(n) == pytest.approx(1.)
    assert abs(n @ omega) < 1e-10
    dp, dn = [(a-b)/.00002 for a, b in zip(preview.at(.12001)[:2], preview.at(.11999)[:2])]
    np.testing.assert_allclose(dp, v, atol=1e-7)
    np.testing.assert_allclose(dn, np.cross(omega, n), atol=1e-7)
    # Later observations must not mutate an approved revision.
    samples[-1][1][1] = .1
    np.testing.assert_allclose(preview.at(.12)[0], p)


def test_motion_preview_obeys_freshness_and_reset():
    ctrl = ExposureController(cfg()['control'], nominal_period=.01)
    ctrl.axis_limits = ctrl.fast_preview = True
    ctrl.prediction_gain = 10.
    calls = []

    def forecast(h):
        calls.append(h)
        return np.zeros(3), np.eye(3)[2], np.array([.1, 0., 0.]), np.zeros(3)

    kw = dict(measured_target_velocity=np.zeros(3), motion_preview=SimpleNamespace(at=forecast))
    for i in range(12):
        t = 1.+i*.01
        ctrl.update(POSE, POSE, t, t-.03, 1., actual_time=t, **kw)
    assert calls and calls[-1] == pytest.approx(.03+ctrl.config['tracking_response_s'])
    calls.clear()
    np.testing.assert_array_equal(ctrl.update(POSE, POSE, 1.12, 1., 1., actual_time=1.12, **kw), np.zeros(6))
    ctrl.reset()
    ctrl.update(POSE, POSE, 1.13, 1.13, 1., actual_time=1.13, **kw)
    assert not calls


@pytest.mark.parametrize('degrees', [-120., -16., 0., 24., 170.])
def test_five_axis_anchor_does_not_pull_back_or_restrict_spin(degrees):
    qp = VisualQP()
    qp.anchor = Rotation.from_euler('z', degrees, degrees=True).as_matrix()
    np.testing.assert_allclose(solve(qp, np.zeros(6)), 0., atol=1e-12)
    assert qp.metrics['roll_deg'] == pytest.approx(-degrees)
    assert qp.metrics['state'] == 'solved'
    # Existing spin must slow down within the acceleration box even beyond 15°.
    qp.previous[5] = -.08 if degrees > 0 else .08
    out = solve(qp, np.zeros(6))
    assert qp.metrics['state'] == 'solved'
    assert out[5] == pytest.approx(np.sign(qp.previous[5])*.065)
    qp.previous[:] = 0.
    qp.anchor = Rotation.from_euler('x', np.pi).as_matrix()
    assert solve(qp, [.1, 0., 0., 0., 0., 0.])[0] > 0.
