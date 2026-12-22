"""The marker preview and the controller must not share motion authority."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from builtin_interfaces.msg import Time
from piper_servo_tracking.msg import SimTrackingFrame

from scripts.task.servo_tracking.cartesian_control import CartesianController, load_control_config
from scripts.task.servo_tracking.node import Backend, pose_values
from scripts.task.servo_tracking.task_priority import brake_drag, stop_at_marker


def test_preview_can_advance_while_motion_waits_for_checked_ik():
    old = np.r_[.2, .1, .3, 0., 0., 0., 1.]
    latest = old.copy()
    latest[1] += .023
    state = SimpleNamespace(marker_display=Mock(), target=latest, approved_target=old.copy(),
                            control_mode='servo', revision=9, valid_revision=8, ghost_revision=8,
                            approved_revision=8, valid=False, preview_q=np.ones(6))
    stamp = Time(sec=12, nanosec=456)
    q = np.arange(6)*.1
    Backend.publish_marker_frame(state, stamp, q)
    msg = state.marker_display.publish.call_args.args[0]
    assert msg.header.stamp == stamp and msg.header.frame_id == 'base_link'
    assert msg.reference == SimTrackingFrame.MARKER and msg.has_target
    np.testing.assert_allclose(msg.feedback, q)
    np.testing.assert_allclose(pose_values(msg.marker), latest)
    np.testing.assert_array_equal(state.approved_target, old)
    assert state.approved_revision == state.ghost_revision == 8
    state.valid_revision = 9  # explicit rejection
    Backend.publish_marker_frame(state, stamp, -q)
    msg = state.marker_display.publish.call_args.args[0]
    assert not msg.has_target
    np.testing.assert_allclose(msg.feedback, -q)
    state.control_mode = 'point'
    state.valid = True
    Backend.publish_marker_frame(state, stamp, q)
    assert not state.marker_display.publish.call_args.args[0].has_target
    state.ghost_revision = 9
    Backend.publish_marker_frame(state, stamp, q)
    msg = state.marker_display.publish.call_args.args[0]
    assert msg.reference == SimTrackingFrame.POINT and msg.has_target
    np.testing.assert_allclose(msg.preview, state.preview_q)


def test_matching_5d_motion_survives_crossing_the_last_verified_sample():
    cfg = dict(rate=100., joint_acceleration=1.5, dls_rotation_weight=.25, dls_damping=.02,
               control=dict(joint_jerk_limit=45., linear_braking_distance=.017, angular_braking_distance=.04))
    pose = np.r_[np.zeros(6), 1.]
    old = pose.copy()
    old[0] -= .002
    jac = np.eye(6)
    jac[5, 5] = 0.  # roll singularity alone does not invalidate the 5-D task
    twist = np.array([.06, 0., 0., .15, 0., 0.])
    for fraction in (-1., 0., .4, 1., 1.5):
        ref = twist*fraction
        ref[3:] *= -1.
        result = brake_drag(jac, twist, pose, old, pose, ref, cfg)
        np.testing.assert_allclose(result[:3], twist[:3]*np.clip(fraction, 0., 1.))
        np.testing.assert_allclose(result[3:], twist[3:]*np.clip(-fraction, 0., 1.))
    for matrix, v in ((jac, twist*5), (np.diag([1., 0., 1., 1., 1., 1.]), twist)):
        # High stopping travel or a rank-deficient task gets no matching credit.
        expect = stop_at_marker(matrix, v, old, pose, True, cfg, np.zeros(6))
        np.testing.assert_allclose(brake_drag(matrix, v, pose, old, pose, v, cfg), expect, atol=1e-12)


def test_verified_marker_swing_uses_irregular_interval_midpoints_and_resets():
    controller = CartesianController(load_control_config())
    times = np.array([-.129, -.094, -.068, -.038, 0.])
    angles = .11*times+.5*.36*times**2
    for angle, dt in zip(np.diff(angles), np.diff(times)):
        controller._target_intervals.append((np.r_[0., 0., 0., angle, 0., 0.], dt))
    np.testing.assert_allclose(controller._marker_rotation_motion(),
                               [[.11, 0., 0.], [.36, 0., 0.]], atol=1e-12)
    for change in (0., -.004, .1):
        controller._target_intervals[-1] = (np.r_[0., 0., 0., change, 0., 0.], .034)
        assert controller._marker_rotation_motion() is None
    controller.reset()
    assert controller._marker_rotation_motion() is None


def test_five_d_coupled_braking_honours_acceleration_beyond_old_roll_limit():
    from scipy.spatial.transform import Rotation
    from scripts.task.servo_tracking.task_priority import TaskPriority

    cfg = dict(control=dict(independent_braking=False, position_normal=True, adaptive_estimator=True),
               joint_acceleration=1.5, command_timeout=.2, trajectory_horizon=.3,
               rate=100., dls_damping=.02, dls_rotation_weight=.25)
    actual = np.r_[np.zeros(3), Rotation.from_euler('z', 45., degrees=True).as_quat()]
    target = np.r_[np.zeros(6), 1.]
    priority = TaskPriority()
    # Even after one deceleration step, axial speed exceeds the .04 rad/s
    # coupled-ramp threshold. The accumulated angle cannot trigger this branch.
    priority.previous = np.array([.12, -.1, 0., .21, 0., .08])
    jog, lo, hi = priority.solve(np.eye(6), np.zeros(6), Rotation.from_quat(actual[3:]).as_matrix(),
                                 -np.ones(6), np.ones(6), cfg, 1., True,
                                 (target, target, np.zeros(6)), actual)
    assert priority.metrics['coupled_ramp'] and priority.metrics['state'] == 'solved'
    assert np.all(jog >= lo-1e-10) and np.all(jog <= hi+1e-10)
    assert np.max(abs(jog-priority.previous)) <= .015+1e-10
    assert jog[5] > 0.  # decelerate within the box, never clip to a roll budget
    np.testing.assert_allclose(jog[:2], [.105, -.085], atol=1e-10)


def test_deceleration_rejects_an_outdated_fit_without_reversing():
    cfg = load_control_config()
    cfg.update(algorithm='feedforward_p', position_tolerance=.00025, position_normal=True, adaptive_estimator=True, tracking_response_s=.039,
               hierarchical_ik=True, independent_braking=True, acceleration_feedforward=True,
               joint_command_mode='mit_tracking', joint_jerk_limit=45.)
    ctrl = CartesianController(cfg, smooth_marker=True)
    ctrl._target_freshness = 1.
    dt = 1./30.
    for speed in (.070, .070, .070, .070, .068):
        ctrl._target_intervals.append((np.r_[speed*dt, np.zeros(5)], dt))
    fit = ctrl._marker_fit()
    assert fit is not None
    _, predicted = ctrl._linear_prediction(.025, 1.)
    assert 0. < predicted[0] < fit[0][0]+(.025+.039)*fit[1][0]
    ctrl._target_freshness = 0.
    delta, velocity = ctrl._linear_prediction(.1, 1.)
    np.testing.assert_array_equal(delta, np.zeros(3))
    np.testing.assert_array_equal(velocity, np.zeros(3))


def test_rviz_audit_rejects_stale_targets_and_unpaired_feedback():
    from tests.servo_marker_trial import audit_pairs

    samples = np.zeros((3, 8))
    samples[:, 0] = [0, 30000000, 60000000]
    samples[:, 1] = [0., .002, .004]
    normals = np.tile([0., 0., 1.], (3, 1))
    measured = [[i*30000000+1000000, *([float(i)]*6)] for i in range(3)]
    paired = [[r[0], True, 0., 0., *r[1:], *r[1:]] for r in measured]

    def audit(goal):
        return audit_pairs(paired, samples, normals, goal, normals, measured)

    clean = audit(samples[:, 1:])
    assert clean['sample_age_max_abs_ms'] == 1.
    assert clean['feedback_mismatches'] == clean['unmatched_inputs'] == clean['input_order_errors'] == 0
    paired[1][-1] += .001
    wrong = samples[[2, 1, 0], 1:]
    wrong[2, 0] = .05
    bad = audit(wrong)
    assert bad['feedback_mismatches'] == bad['unmatched_inputs'] == bad['input_order_errors'] == 1
    assert audit(wrong+1.)['sample_age_median_ms'] is None


def test_hold_uses_position_and_normal_only_in_five_axis_mode():
    from scipy.spatial.transform import Rotation
    target = np.r_[np.zeros(6), 1.]
    state = SimpleNamespace(dragging=False, valid=True, valid_revision=1, revision=1,
                            approved_target=target, hold_future=None, settle_since=0.,
                            settle_q=np.zeros(6), hold_gate=Mock(), joint_epoch=1,
                            config=dict(control=dict(position_normal=True),
                                        hold_position_tolerance=.001, hold_orientation_tolerance=.01,
                                        hold_joint_stability=.003, hold_settle_time=.3))
    def hold(axis, normal_mode):
        state.config['control']['position_normal'] = normal_mode
        state.settle_q = np.zeros(6)
        state.settle_since = 0.
        measured = np.r_[np.zeros(3), Rotation.from_euler(axis, 75., degrees=True).as_quat()]
        Backend.maybe_hold(state, np.zeros(6), measured)

    hold('z', False)
    hold('x', True)
    state.hold_gate.call_async.assert_not_called()
    hold('z', True)
    state.hold_gate.call_async.assert_called_once()
