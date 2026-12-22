"""Five-axis controller and marker admission. No ROS graph or device."""
import argparse
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import InteractiveMarkerControl

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.common.servo.executor import DT, HZ
from scripts.task.common.servo.feedback import target_feedback
from scripts.task.common.servo.kinematics import joint_speed_limits
from scripts.task.common.servo.qp import FiveAxisQP
from scripts.task.common.servo.target import TrackingTarget
from scripts.task.common.servo.task_priority import normal_error, tool_roll
from scripts.task.common.servo_rviz import rviz_config, tracking_frame
from scripts.task.common.servo_sim import robot_description
from scripts.task.servo_tracking.ideal_marker import MarkerPlant, endpoint
from scripts.task.servo_tracking.marker_target import MarkerMotion, manual_pose
from scripts.task.servo_tracking.node import make_marker, pose_values
from scripts.task.servo_tracking.run import configure_tracking, marker_defaults
from scripts.task.visual_servo.constrained_control import VisualQP

POSE = np.r_[.25, .08, .31, Rotation.from_euler('xyz', [.5, -.3, .9]).as_quat()]


def local(pose, axis, radians):
    return np.r_[pose[:3], (Rotation.from_quat(pose[3:])*Rotation.from_euler(axis, radians)).as_quat()]


def test_marker_policy_and_shared_solver():
    assert FiveAxisQP is VisualQP
    def flags(mode='sim', task=None, profile=None):
        return NS(mode=mode, task_space=task, control_config=profile, velocity_servo=False,
                  predictive=False, nullspace=False)
    args = flags()
    marker_defaults(args)
    assert args.task_space == 'position-normal' and args.velocity_servo and args.predictive and args.nullspace
    for other, visual, visit in [(flags('real'), None, None), (flags(), {}, None), (flags(), None, (1,)),
                                 (flags(task='pose'), None, None), (flags(profile='custom'), None, None)]:
        marker_defaults(other, visual, visit)
        assert not other.predictive and not other.velocity_servo and not other.nullspace
    args.mode = 'real'
    with pytest.raises(SystemExit):
        configure_tracking(argparse.ArgumentParser(), args, {'control': {}})


def test_marker_controls_and_local_tilt():
    handles = {c.name: c for c in make_marker(POSE, {}, True).controls}
    assert set(handles) == {'move_free', 'move_x', 'move_y', 'move_z', 'rotate_x', 'rotate_y'}
    assert 'rotate_z' in {c.name for c in make_marker(POSE, {}, False).controls}
    previous = POSE.copy()
    for axis in 'xy':
        name = 'rotate_'+axis
        assert handles[name].orientation_mode == InteractiveMarkerControl.INHERIT
        turned = local(previous, axis, .1)
        turned[:3] += .05
        target = manual_pose(previous, turned, name)
        np.testing.assert_allclose(target[:3], previous[:3])
        assert np.linalg.norm(normal_error(target, turned)) < 1e-10
        assert abs(tool_roll(previous, target)) < 1e-10
        previous = target
    # Translation latches the adjusted normal, including when the measured TCP lags.
    for name in ('move_free', 'move_x', 'move_y', 'move_z'):
        proposal = POSE.copy()
        proposal[:3] += .01
        result = manual_pose(previous, proposal, name)
        np.testing.assert_allclose(result[3:], previous[3:])
        np.testing.assert_allclose(result[:3], proposal[:3])
    np.testing.assert_allclose(manual_pose(previous, local(previous, 'z', 1.), ''), previous)
    with pytest.raises(ValueError):
        manual_pose(previous, previous, 'rotate_z')


def test_target_ownership_and_release():
    motion = MarkerMotion()
    src = POSE.copy()
    for i in range(12):
        src[0] += .001
        target = motion.update(src, 1.+i*.02, i, True)
    assert target.velocity[0] > .03
    src[0] += .01
    assert target.position[0] < src[0]
    with pytest.raises(ValueError):
        target.pose[2] = 0.
    spy = Mock()
    for time in (.8, 1.4):
        with pytest.raises(ValueError):
            target_feedback(spy, target, POSE, time, 1.)
    spy.update.assert_not_called()
    for source, revision, stamp in [('camera', 12, 1.25), ('marker', 10, 1.25), ('marker', 13, 1.21)]:
        with pytest.raises(ValueError):
            TrackingTarget(POSE, stamp, source, revision, 2., True).check(1.3, target)
    release = motion.update(src, 1.24, 12, False)
    assert not release.moving and release.velocity is None and release.angular is None
    assert not motion.metric.samples
    next_drag = motion.update(src, 1.25, 13, True)
    np.testing.assert_array_equal(next_drag.velocity, np.zeros(3))


def test_independent_marker_preview():
    from builtin_interfaces.msg import Time
    config = rviz_config(marker=True)
    displays = config['Visualization Manager']['Displays'][0]['Displays']
    assert any(d['Class'].endswith('/InteractiveMarkers') for d in displays)
    assert any(d['Class'].endswith('/SimTrackingDisplay') for d in displays)
    frame = tracking_frame(Time(sec=1), np.arange(6.), POSE, None)
    assert frame.reference == frame.MARKER and frame.has_target
    np.testing.assert_allclose(pose_values(frame.marker), POSE)
    np.testing.assert_allclose(frame.feedback, np.arange(6.))


def test_drag_reverse_release_tilt_and_rejection(tmp_path):
    robot = robot_description(d405_front_tcp())
    plant = MarkerPlant.create(robot, tmp_path)
    try:
        initial = plant.handle.copy()
        history = [plant.q]
        for i in range(820):
            proposed = initial.copy()
            proposed[1] += .05*DT*(min(i, 80)-min(max(i-80, 0), 100))
            event = (proposed, 'move_y', i < 180) if i <= 180 and i % 6 == 0 else None
            if 400 <= i <= 520 and (i-400) % 6 == 0:
                proposed = local(initial, 'x', .09*(i-400)/120)
                event = (proposed, 'rotate_x', i < 520)
            history.append(plant.step(event))
            if i in (180, 520):
                assert not plant.target.moving and plant.target.velocity is None
            if i in (390, 819):
                actual = plant.model.pose(plant.q)
                assert np.linalg.norm(actual[:3]-plant.handle[:3]) < .001
                assert np.linalg.norm(normal_error(plant.handle, actual)) < np.deg2rad(2.)
                assert not np.any(np.ptp(history[-50:], axis=0))
        np.testing.assert_allclose(plant.handle[1], initial[1]-.005)
        np.testing.assert_allclose(plant.handle[3:], local(initial, 'x', .09)[3:])
        assert HZ == 200
        diffs = np.array(history)
        for cap in (joint_speed_limits(plant.config), 12., 180.):
            diffs = np.diff(diffs, axis=0, prepend=diffs[:1])/DT
            assert np.all(abs(diffs) <= cap+1e-7)
        before = plant.q.copy()
        invalid = plant.handle.copy()
        invalid[0] = 2.
        with pytest.raises(ValueError):
            plant.step((invalid, 'move_x', True))
        np.testing.assert_array_equal(plant.q, before)
        assert plant.handle[0] != 2.
        plant.reset()
        plant.step((plant.handle, 'move_y', True))
        for _ in range(16):
            plant.step()
        assert not plant.target.moving
    finally:
        plant.probe.close()


def test_current_model_and_zero_edge_fixtures_have_distinct_limits():
    from tests.test_servo_raw_reset import URDF, RobotModel
    model = RobotModel(URDF.read_text(), tip='link6')
    # The checked-out URDF allows motion on both sides of J2/J3 zero.
    raw = np.array([0., -.0005, .0002, 0., 0., 0.])
    np.testing.assert_array_equal(model.planning_joints(raw), raw)
    for joint, edge, sign in ((1, model.lower[1], -1), (2, model.upper[2], 1)):
        out = raw.copy()
        out[joint] = edge+sign*.0002
        with pytest.raises(ValueError):
            model.check_feedback(out, zero_tolerance=.001)


@pytest.mark.parametrize('scenario', ['combined', 'sweep'])
def test_marker_benchmark_150(tmp_path, scenario):
    from tests.visual_movej_ideal import run
    scores = run(tmp_path, cycles=1, scenario=scenario, source='marker')
    assert scores['meets_goal'] and scores['position_bound_mm'] < 1. and scores['normal_bound_deg'] < 2.
    assert np.isfinite(scores['max_roll_deg']) and scores['min_clearance_mm'] >= 12.


def test_large_translation_accepts_first_free_solution_and_retains_normal(tmp_path):
    plant = MarkerPlant.create(robot_description(d405_front_tcp()), tmp_path)
    try:
        target = plant.handle.copy()
        # A free minimum-norm solution for this translation rolls by -16.24°.
        target[1] += .080
        guess = endpoint(plant.model, plant.q, target, plant.config['joint_margin'])
        preview = plant.model.pose(guess)
        assert np.rad2deg(tool_roll(target, preview)) == pytest.approx(-16.24, abs=.02)
        assert np.linalg.norm(target[:3]-preview[:3]) < 1e-6
        assert np.linalg.norm(normal_error(target, preview)) < 1e-5
        plant.step((target, 'move_y', True))
        plant.step((target, 'move_y', False))
        for _ in range(500):
            plant.step()
        actual = plant.model.pose(plant.q)
        assert np.linalg.norm(target[:3]-actual[:3]) < .001
        assert np.linalg.norm(normal_error(target, actual)) < np.deg2rad(2.)
        plant.inspector.check(plant, plant.q, local(actual, 'z', 1.))
        assert plant.inspector.max_roll == pytest.approx(1.)
        plant.bounds = actual[:3]+.01, actual[:3]+.02
        with pytest.raises(ValueError, match='工作空间越界'):
            plant.inspector.check(plant, plant.q, local(actual, 'z', 1.))
    finally:
        plant.probe.close()


def test_clearance_certificate_and_exact_fallback(tmp_path):
    plant = MarkerPlant.create(robot_description(d405_front_tcp()), tmp_path)
    try:
        inspector, probe = plant.inspector, plant.probe
        assert np.all(inspector.radii > 0.)
        rng = np.random.default_rng(2048)
        for _ in range(32):
            q = plant.q+rng.uniform(-.1, .1, 6)
            lower = probe.distance-inspector.radii @ abs(q[3:]-probe.anchor)
            assert lower <= probe.exact(q)[0]+1e-8
        probe.exact = Mock(return_value=(.011, np.zeros(6)))
        inspector.clearance(probe, plant.q)
        probe.exact.assert_not_called()
        with pytest.raises(ValueError, match='连接件间隙'):
            inspector.clearance(probe, plant.q+1.)
        inspector.radii = None
        with pytest.raises(ValueError, match='连接件间隙'):
            inspector.clearance(probe, plant.q)
    finally:
        plant.probe.close()


def test_prepared_probe_waits_for_current_pose_only(tmp_path):
    plant = MarkerPlant.create(robot_description(d405_front_tcp()), tmp_path)
    try:
        probe = plant.probe
        q = plant.q.copy()
        q[4] += .02
        expected, gradient = probe.exact(q)
        probe.prepare(q)
        assert probe.pending is not None
        result = probe.sample(q)
        assert probe.pending is None and expected == result.distance
        np.testing.assert_array_equal(gradient, result.gradient)
    finally:
        plant.probe.close()
