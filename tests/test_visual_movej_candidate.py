"""Offline candidate checks. No live topics, nodes, camera or hardware."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import json

import numpy as np
import pytest

from scripts.task.visual_servo.geometry import settings
from scripts.task.visual_servo.movej_candidate import check_lens, check_profile, reference_lens
from scripts.task.visual_servo.movej_response import analyse
from scripts.task.visual_servo.backend import VisualBackend


def test_movej_candidate_is_explicit_and_has_no_fixed_hardware_delay():
    cfg = settings(Path('scripts/task/visual_servo/config/movej_real.yaml'))
    assert cfg['movej_candidate'] is True
    assert cfg['workspace_min_m'] is cfg['workspace_max_m'] is None
    check_profile(cfg, 'real', 'movej', 200)
    for args in [('sim','movej',200), ('real','mit',200), ('real','movej',100)]:
        with pytest.raises(ValueError):
            check_profile(cfg, *args)
    for change in [dict(default_speed_scale=1.), dict(tracking_response_s=.055)]:
        with pytest.raises(ValueError):
            check_profile(dict(cfg, **change), 'real', 'movej', 200)


def test_zero_jog_brakes_through_guard_before_position_hold():
    from tests.test_visual_movej import guard, Guard, Time
    from scripts.task.common.servo.joint_velocity import BoundedVelocityFilter
    g = guard(True)
    g.config.update(rate=200., joint_acceleration=3., joint_speed=3.)
    g.velocity_filter = BoundedVelocityFilter(3., 45.)
    clock = iter(range(0, 2_000_000_000, 5_000_000))
    g.get_clock = lambda: NS(now=lambda: Time(nanoseconds=next(clock)))
    actual = np.zeros(6)
    samples = []
    for i in range(200):
        v = [.65, -.2, .1, 0., 0., 0.] if i < 90 else [0.]*6
        Guard.forward_velocity(g, NS(points=[NS(velocities=v)]), actual)
        packet = g.driver_output.publish.call_args.args[0]
        assert not packet.velocity
        actual = np.asarray(packet.position)
        samples.append((actual.copy(), g.previous_velocity.copy(), g.velocity_filter.a.copy()))
    q, v, a = np.moveaxis(np.array(samples), 1, 0)
    assert v[90,0] > .6 and v[-1,0] < .001
    assert q[-1,0] > q[90,0] and np.all(np.diff(q[90:,0]) >= 0.)
    assert np.max(abs(a)) <= 3. and np.max(abs(np.diff(a, axis=0))) <= 45.*.005+1.e-10


def test_lens_checks_before_and_during_motion(tmp_path):
    info = dict(width=1280,height=720,distortion_model='plumb_bob',
                k=[650.,0.,640.,0.,650.,360.,0.,0.,1.], d=[0.]*5)
    sample = dict(camera_info=info)
    path = tmp_path/'samples.json'
    for rows in ([], [{}], [sample,dict(camera_info=dict(info, width=640))]):
        path.write_text(json.dumps(rows))
        with pytest.raises(ValueError):
            reference_lens(tmp_path)
    path.write_text(json.dumps([sample, sample]))
    expected = reference_lens(tmp_path)
    check_lens(NS(**info), expected)
    node = NS(expected_lens=expected, inputs=NS(frame='optical'), view=None,
              view_source_ok=True, active=True, stop_tracking=Mock())
    assert '内参' in VisualBackend.start_issue(node)
    for change in (dict(width=640),dict(d=[1.]*5),dict(k=[610.,*info['k'][1:]])):
        VisualBackend.on_camera_info(node, NS(**dict(info, **change),header=NS(frame_id='optical')))
        assert node.view is None
    assert node.stop_tracking.call_count == 3


def test_response_estimate_has_no_result_for_unexcited_axis_or_gap():
    t = np.arange(0., 4., .005)
    q = np.zeros((len(t),6))
    q[:,0] = .01*np.sin(4*t)
    y = np.vstack((np.zeros((9,6)), q[:-9]))
    result = analyse(list(zip(t,q)), list(zip(t,y)))
    assert result['axes']['J1']['lag_ms'] == 45
    assert result['axes']['J2']['lag_ms'] is None
    gapped = np.r_[t[:120], t[120:]+.1]
    result = analyse(list(zip(gapped,q)), list(zip(gapped,y)))
    assert result['gaps_over_40ms'] == 1
    assert result['axes']['J1']['lag_ms'] is None
    with pytest.raises(ValueError):
        analyse(list(zip(t[::-1],q)), list(zip(t,y)))


def test_rgb_ideal_positions_through_guard_and_driver_stub(tmp_path):
    from tests.visual_movej_ideal import run
    from tests.test_visual_movej import guard, Guard, Time
    from scripts.task.common.servo.joint_velocity import BoundedVelocityFilter
    from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
    from scripts.task.servo_tracking.core import JOINTS
    import cv2
    cv2.setNumThreads(1)
    result = run(tmp_path, source='rgb', cycles=1)
    assert result['meets_goal']
    with np.load(tmp_path/'trace.npz') as data:
        q = data['joints_rad']
    # Open-loop, scaled rehearsal of the emitted directions. No node is
    # instantiated. Test filter/quantization/dispatch, not MoveIt Servo dynamics.
    g = guard(True)
    g.config.update(rate=200., joint_acceleration=3.)
    g.velocity_filter = BoundedVelocityFilter(3., 45.)
    clock = iter(range(0,10_000_000_000,5_000_000))
    g.get_clock = lambda: NS(now=lambda: Time(nanoseconds=next(clock)))
    arm = Mock()
    stub = NS(agx_arm=arm, arm_joint_names=JOINTS, fast_mode=False)
    actual = np.zeros(6)
    velocity = []
    for v in np.vstack((np.zeros((10,6)), np.diff(q,axis=0)*20., np.zeros((150,6)))):
        Guard.forward_velocity(g, NS(points=[NS(velocities=v)]), actual)
        packet = g.driver_output.publish.call_args.args[0]
        assert not packet.velocity and not packet.effort
        AgxArmRosNode._control_arm_joints(stub, dict(zip(packet.name,packet.position)))
        actual = np.array(arm.move_j.call_args.args[0])
        np.testing.assert_allclose(np.rad2deg(actual)*1000., np.rint(np.rad2deg(actual)*1000.), atol=1e-8)
        velocity.append(g.previous_velocity.copy())
    assert arm.move_j.call_count == len(velocity)
    arm.move_mit.assert_not_called()
    arm.move_js.assert_not_called()
    assert np.max(abs(velocity[-1])) < 1.e-6
    acceleration = np.diff(velocity,axis=0)*200.
    assert np.abs(acceleration).max() <= 3.+1e-9
    assert np.abs(np.diff(acceleration,axis=0)*200.).max() <= 45.+1e-9


@pytest.mark.parametrize('method', ['frame', 'metric'])
def test_movej_predictor_launch_arguments_only(monkeypatch, method):
    import sys
    from scripts.task.visual_servo import run
    from scripts.task.servo_tracking import run as launcher
    from scripts.tools.tcp_calibration import session
    launch = Mock()
    monkeypatch.setattr(launcher, 'main', launch)
    monkeypatch.setattr(run, 'load_camera_messages', Mock())
    monkeypatch.setattr(run, 'calibration', Mock(return_value=(None, None, {'directory': 'eye'})))
    monkeypatch.setattr('scripts.task.visual_servo.movej_candidate.reference_lens', Mock())
    monkeypatch.setattr('scripts.task.visual_servo.clock_health.preflight', lambda: '')
    monkeypatch.setattr(session, 'profile_from_file', lambda path: {'position_m': [0., -.054, .086]})
    monkeypatch.setattr(sys, 'argv', ['run.py', '--mode', 'real', '--executor', 'movej',
        '--movej-rate-hz', '200', '--config', 'scripts/task/visual_servo/config/movej_real.yaml',
        '--velocity-servo', '--predictive', '--record-trial', '--effector-type', 'd405_connector',
        '--tcp-file', 'test.yaml', '--handeye-dir', 'eye', '--predictor', method])
    run.main()
    assert launch.call_args.kwargs['visual']['visual_predictor'] == method
    assert '200' in launch.call_args.args[0]


def test_prediction_cannot_set_execution_limits():
    from scripts.task.visual_servo.geometry import TargetContinuity
    cfg = settings(Path('scripts/task/visual_servo/config/movej_real.yaml'))
    assert TargetContinuity(cfg).metric is None
    assert TargetContinuity(dict(cfg, prediction=dict(cfg['prediction'], method='metric'))).metric is not None
    for change in [dict(method='bad'), dict(joint_acceleration=12.), dict(horizon_s=.25), dict(camera_hz=200)]:
        with pytest.raises(ValueError):
            check_profile(dict(cfg, prediction=dict(cfg['prediction'], **change)), 'real', 'movej', 200)


def test_approved_frame_prediction_uses_exposure_once_and_never_renews_it():
    from tests.test_visual_multirate import observation
    from tests.test_visual_real_qp import backend, CONFIG
    from scripts.task.visual_servo.frame_motion import ApprovedFrames
    from scripts.task.common.servo.feedback import target_feedback
    from scripts.task.common.servo.target import TrackingTarget
    b = backend(CONFIG/'movej_real.yaml')
    f = ApprovedFrames(b.visual)
    for i in range(7):
        goal = observation(.06*i/30)
        stamp = 1000.+i/30
        sample = 10.+i/30
        now = sample+.060
        approved = TrackingTarget(goal.pose, sample, 'camera', i, sample+.090, True)
        f.remember(i, stamp, goal)
        assert f.forecast(approved, stamp+.001, now, 1., lambda p: '') is None
        result = f.forecast(approved, stamp, now, 1., lambda p: '')
        if i < 3:
            assert result is None
    assert result.revision == i and result.observed_at == sample
    assert result.stamp == now and result.valid_until == approved.valid_until
    assert result.position[0] == pytest.approx(goal.pose[0]+.06*.060, abs=.00005)
    target_feedback(b.controller, result, goal.pose, now, 1., actual_time=now, received_time=sample+.045)
    np.testing.assert_allclose(b.controller.tracking_goal, result.pose)
    assert b.controller.motion_diagnostics['prediction_age_s'] == 0.
    assert f.forecast(approved, stamp, now+.005, 1., lambda p: 'X上限') is None
    assert f.forecast(approved, stamp, now+.031, 1., lambda p: '') is None
    assert len(f.fit.history) == 7
    f.reset()
    assert f.forecast(approved, stamp, now, 1., lambda p: '') is None
    assert not f.fit.history


@pytest.mark.parametrize('j2', [0., 22.35])
def test_folded_movej_avoids_outward_j3_and_can_still_approach(j2):
    from tests.test_visual_real_qp import backend, CONFIG
    from scripts.task.common.servo.velocity import tracking_step
    from scripts.task.common.servo.qp import FiveAxisQP
    from servo_tracking.core import RobotModel
    from tests.visual_servo_kinematics import URDF
    b = backend(CONFIG/'movej_real.yaml')
    b.config['rate'] = 200
    b.config['control'].update(joint_command_mode='movej_tracking', hierarchical_ik=True)
    model = RobotModel(URDF.read_text(), tip='link6', tip_offset=[.002877, -.054, .086246, 0., 0., 0.])
    q = np.zeros(6)
    q[1] = np.deg2rad(j2)
    p = model.pose(q)
    tilt = np.array([0., 0., 1.])
    seed = np.deg2rad([5., 94., -19., -3., -72., 1.])
    def solve(twist, approach, ref=None):
        return tracking_step(q, twist, model, b.config, .1, seed, normal_axis=tilt, priority=FiveAxisQP(),
                             moving_goal=(p,model.pose(seed),np.zeros(6)), movej_approach=approach,
                             reference=ref, report_ratio=False)[0]
    twist = np.r_[.028, .005, -.008, -.05, .1, .5]
    v = solve(twist, True)
    assert v[2] <= 1e-10 and np.dot((model.jacobian(q) @ v)[:3], twist[:3]) > 0.
    assert np.max(abs(v)) <= b.config['joint_acceleration']/200+1e-8


@pytest.mark.parametrize('sign', [1., -1.])
def test_movej_reference_lead_only_tapers_outward_velocity(sign):
    from tests.test_visual_real_qp import backend, CONFIG
    b = backend(CONFIG/'movej_real.yaml')
    b.config['control']['joint_command_mode'] = 'movej_tracking'
    box = np.ones(6)
    error = np.zeros(6)
    error[0] = sign*.095
    def solve(direction):
        twist = np.zeros(6)
        twist[0] = direction*.1
        return b.priority.solve_five_axis(np.eye(6), twist, np.r_[np.zeros(6), 1.], -box, box,
            (box, box), b.config, 1., .005, None, None, None, None, reference_error=error)
    assert abs(solve(sign)[0]) < 1e-8
    assert sign*solve(-sign)[0] < -.001


def test_sampled_predictors_share_exposure_clock_and_executor(tmp_path):
    from tests.visual_movej_ideal import run
    traces = []
    for method in ['metric', 'frame']:
        output = tmp_path/method
        output.mkdir()
        summary = run(output, cycles=1, source='sampled', prediction=method)
        assert summary['hz'] == 200 and summary['observation_hz'] == 30.
        with np.load(output/'trace.npz') as trace:
            traces.append([trace[k] for k in ['times_s', 'exposure_s', 'observed_at_s', 'measured_center_normal']])
    for left, right in zip(*traces):
        np.testing.assert_allclose(left, right, atol=1.e-10)


def test_backend_frame_only_follows_current_full_approval(monkeypatch):
    from tests.test_visual_multirate import observation
    from tests.test_visual_real_qp import backend, CONFIG
    from scripts.task.visual_servo.frame_motion import ApprovedFrames
    b = backend(CONFIG/'movej_real.yaml')
    f = ApprovedFrames(b.visual)
    vars(b).update(frame_predictor=f, boundary='', frozen_revision=None, fresh=lambda: True,
                   approval_fresh=lambda: True, feedforward_restart_revision=-1, nearby_revision=-1,
                   stationary_since=None, feedforward_samples={}, acceleration_samples={}, trim_samples={},
                   angular_feedforward_samples={}, linear_feedforward=np.zeros(3), scale=1.,
                   candidate_boundary=lambda p: '', shape_view=lambda actual, twist: twist)
    monkeypatch.setattr('scripts.task.visual_servo.backend.time.monotonic', lambda: now)
    for i in range(6):
        frame = observation(.05*i/30)
        source = 500.+i/30
        sample = 20.+i/30
        now = sample+.060
        f.remember(i, source, frame)
        vars(b).update(approved_target=frame.pose.copy(), approved_sample_time=sample,
                       approval_exposure=source, approved_target_time=sample+.05, feedback=NS(stamp=now),
                       approved_revision=i, deadlines={i: sample+.22})
        VisualBackend.control_twist(b, frame.pose)
    assert b.feedforward_state == 'active' and f.status == 'predicted'
    assert b.frame_lead_s == pytest.approx(.06)
    assert b.controller.tracking_goal[0] == pytest.approx(frame.pose[0]+.003, abs=.00005)
    np.testing.assert_array_equal(b.approved_target, frame.pose)
    f.forecast = Mock(side_effect=AssertionError('分段、保持和重启时不能外推'))
    for condition in [dict(nearby_revision=i), dict(boundary='hold'), dict(frozen_revision=i),
                      dict(feedforward_restart_revision=i), dict(approval_fresh=lambda: False)]:
        state = NS(**dict(vars(b), **condition))
        now += .005
        VisualBackend.control_twist(state, frame.pose)
    f.forecast.assert_not_called()
