"""Predictive tracking contracts. No ROS graph or robot connection."""
import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.cartesian_control import allocate_acceleration
from scripts.task.servo_tracking.task_priority import (
    TaskPriority, brake_components, hierarchy, normal_error, swing_target)
from scripts.task.visual_servo.observation import WorkpointMotion


def test_roll_free_orientation_and_antipodal_normal():
    actual = np.r_[np.zeros(6), 1.]
    target = np.r_[np.ones(3), Rotation.from_euler('z', 1.).as_quat()]
    np.testing.assert_allclose(swing_target(target, actual), np.r_[np.ones(3), actual[3:]])
    target[3:] = Rotation.from_euler('x', np.pi).as_quat()
    assert np.isclose(np.linalg.norm(normal_error(target, actual)), np.pi)


def test_independent_braking_retains_moving_reference():
    request = np.array([.1, 0, 0, 1., 0, 0])
    ref = .5*request
    control = dict(linear_acceleration=.5, angular_acceleration=2.)
    for axis in (0, 3):
        error = np.ones(6)
        error[axis] = 0.
        result = brake_components(request, ref, error, control, .5, .05)
        assert np.isclose(result[axis], ref[axis])
        assert result[3-axis] == request[3-axis]


def test_visual_braking_retains_only_matching_motion():
    from scripts.task.visual_servo.velocity import brake_workpoint
    pose = np.r_[np.zeros(6), 1.]
    twist = np.array([.12, 0., 0., .65, 0., 0.])
    cfg = dict(dls_rotation_weight=.25, dls_damping=.02, rate=100.,
               joint_acceleration=1.5, control=dict(joint_jerk_limit=45.))
    for gain in (0., -1., .25, 1., 2.):
        ref = twist * gain
        ref[3:] *= -1.
        result = brake_workpoint(np.eye(6), twist, pose, pose, True, cfg, ref)
        np.testing.assert_allclose(result[:3], twist[:3]*np.clip(gain, 0., 1.))
        np.testing.assert_allclose(result[3:], twist[3:]*np.clip(-gain, 0., 1.))


def test_visual_acceleration_uses_bounded_elapsed_time_and_limits_wrist_motion():
    cfg = dict(control=dict(independent_braking=False), joint_acceleration=1.5, command_timeout=.2,
               rate=100., dls_damping=.02, dls_rotation_weight=.25)
    pose = np.r_[np.zeros(6), 1.]
    moving = (pose, pose, np.zeros(6))
    for dt, maximum in ((.005, .0075), (.02, .03), (.04, .03), (.3, .015)):
        priority = TaskPriority()
        velocity, _, _ = priority.solve(np.eye(6), np.ones(6), np.eye(3), -np.ones(6), np.ones(6),
                                        cfg, .5, True, moving, pose, period=dt)
        assert priority.metrics['coupled_ramp']
        assert priority.metrics['state'] == 'solved'
        assert np.isclose(np.max(abs(velocity)), maximum)
        assert abs(velocity[5]) < 1e-9


def test_acceleration_feedback_uses_remaining_radius():
    result, share = allocate_acceleration(np.array([.3, 0, 0]), np.array([0., 1., 0.]), .5)
    np.testing.assert_allclose(result, [.3, .4, 0.])
    assert np.isclose(share, .4)


def test_secondary_preserves_primary_with_fixed_and_saturated_axes():
    jac = np.eye(6)
    jac[0, 3] = 1.
    lower = -np.ones(6)
    lower[1] = 1.
    result = hierarchy(jac, np.array([1.5, 0., 0., -3., 0., 1.]), lower, np.ones(6),
                       np.zeros(6), np.eye(3), True, .02)
    np.testing.assert_allclose(jac[:3] @ result, [1.5, 1., 0.], atol=1e-9)
    assert np.max(abs(result)) <= 1.+1e-9
    assert abs(result[5]) < 1e-9


def test_joint_acceleration_and_rank_loss():
    cfg = dict(control=dict(independent_braking=False), joint_acceleration=1.5,
               rate=100., dls_damping=.02, dls_rotation_weight=.25)
    priority = TaskPriority()
    for jac in (np.eye(6), np.zeros((6, 6))):
        v, low, high = priority.solve(jac, np.ones(6), np.eye(3), -np.ones(6),
                                      np.ones(6), cfg, .5, True, None, None)
        assert np.all(abs(v-priority.previous) <= .01500001)
        assert np.all((v >= low-1e-9) & (v <= high+1e-9))
        priority.previous = v
    priority.reset()
    assert priority.anchor is None and not priority.previous.any()


def test_workpoint_curvature_turn_and_stale_reset():
    cfg = dict(feedforward_filter_s=.12, stationary_position_m=.004, max_age_s=.22,
               linear_acceleration_mps2=.55, normal_goal_rate_deg_s=28.,
               feedforward_gain=1., feedforward_max_mps=.12)
    motion = WorkpointMotion(cfg, adaptive=True)
    for t in np.arange(-.4, .01, .04):
        p = np.array([-.1*t*t, 0., 0.])
        n = Rotation.from_euler('x', .2*t).apply([0., 0., 1.])
        _, v = motion.update(t, p, p, normal=n)
    assert abs(v[0]) < .001 and motion.acceleration[0] < -.19
    assert .18 < motion.rotation_motion[0, 0] < .21
    jump = p+np.array([.28, 0., 0.])
    _, v = motion.update(.04, jump, jump)
    assert len(motion.samples) == 1 and not v.any()
    _, v = motion.update(.5, p, p)
    assert not v.any() and motion.rotation_motion is None and not motion.acceleration.any()



def test_repeated_turn_fit_drops_on_innovation():
    motion = WorkpointMotion({}, adaptive=True)
    for t in np.arange(-1.8, .01, .04):
        motion.history.append((t, np.array([.025*np.cos(3.2*t), 0., 0.])))
    _, v, a = motion._oscillation()
    assert abs(v[0]) < .001 and a[0] < -.24
    motion.history.append((.04, np.zeros(3)))
    assert motion._oscillation() is None


def test_view_reserve_only_intervenes_on_worsening_tilt():
    from scripts.task.visual_servo.velocity import reserve_normal_motion
    jac = np.zeros((6, 6))
    jac[0, 0] = .1
    jac[3, 0] = -1.
    request = np.array([.01, 0., 0., .1, 0., 0.])
    v = np.array([.1, 0., 0., 0., 0., 0.])
    lo, hi = -v, v
    for sign in [-1., 1.]:
        error = np.array([sign*.04, 0., 0.])
        result = reserve_normal_motion(v, jac, np.eye(3), request, error, lo, hi, .15, .2)
        if sign > 0.:
            assert (jac @ result)[3] > 0.
        else:
            np.testing.assert_array_equal(v, result)
        assert np.all((result >= lo) & (result <= hi))


def test_view_reserve_cannot_trade_tilt_for_camera_spin():
    from scripts.task.visual_servo.velocity import reserve_normal_motion
    jac = np.zeros((6, 6))
    jac[3, 0] = jac[5, 0] = 1.
    prior = np.zeros(6)
    result = reserve_normal_motion(prior, jac, np.eye(3), np.array([0., 0., 0., .2, 0., 0.]),
                                   np.array([.04, 0., 0.]), -np.ones(6), np.ones(6), .15, .2)
    np.testing.assert_array_equal(prior, result)


def test_large_marker_roll_is_diagnostic_only():
    from scripts.task.servo_tracking.task_priority import tool_roll
    target = np.r_[np.zeros(6), 1.]
    for sign in (-1, 1):
        actual = np.r_[np.zeros(3), Rotation.from_euler('z', sign*66.56, degrees=True).as_quat()]
        assert np.isclose(np.rad2deg(tool_roll(target, actual)), sign*66.56)
        assert np.linalg.norm(normal_error(target, actual)) == 0.
        cfg = dict(control=dict(independent_braking=False, position_normal=True, adaptive_estimator=True),
                   joint_acceleration=1.5, rate=100., dls_damping=.02, dls_rotation_weight=.25)
        solver = TaskPriority()
        jog, _, _ = solver.solve(np.eye(6), np.zeros(6), Rotation.from_quat(actual[3:]).as_matrix(),
                                 -np.ones(6), np.ones(6), cfg, 1., True,
                                 (target, target, np.zeros(6)), actual)
        assert solver.metrics['state'] == 'solved'
        assert np.isclose(solver.metrics['roll_deg'], sign*66.56)
        np.testing.assert_array_equal(jog, np.zeros(6))


def test_marker_roll_sign_independent_and_tilt_invariant():
    from scripts.task.servo_tracking.task_priority import tool_roll
    start = Rotation.from_euler('xyz', [.5, .1, -.7])
    target = np.r_[np.zeros(3), start.as_quat()]
    actual = np.r_[np.ones(3), -(start*Rotation.from_euler('x', .3)*Rotation.from_euler('z', .15)).as_quat()]
    assert np.isclose(tool_roll(target, actual), .15)


def test_marker_stop_includes_matching_feedforward_and_joint_coupling():
    from scripts.task.servo_tracking.task_priority import stop_at_marker
    config = dict(dls_rotation_weight=.25, dls_damping=.02, rate=100.,
                  joint_acceleration=1.5, control=dict(joint_jerk_limit=45.))
    actual = np.r_[np.zeros(6), 1.]
    target = np.r_[.01, 0., 0., Rotation.from_rotvec([.1, 0., 0.]).as_quat()]
    jac = np.eye(6)
    jac[0, 3] = .4
    fast = np.array([.3, 0., 0., 0., 0., 0.])
    both = fast.copy()
    both[3] = .75  # angular contribution cancels translation in joint 1
    def limited(v, goal):
        return stop_at_marker(jac, v, goal, actual, True, config, v)
    assert 0 < limited(both, target)[0] < limited(fast, target)[0] < fast[0]
    np.testing.assert_allclose(limited(both, actual), 0.)
    np.testing.assert_allclose(limited(.1*fast, actual), .1*fast)
    assert limited(-fast, target)[0] == 0.


def test_shared_brake_reserves_filtered_travel_in_both_directions():
    from scripts.task.servo_tracking.joint_velocity import (
        JointVelocityFilter, MitBrake, coordinated_bounds, MIT_EXPIRY_S)
    a, jerk, dt = 1.5, 45., .01
    filt = JointVelocityFilter(a, jerk)
    q = np.zeros(6)
    prior = np.zeros(6)
    speed = np.zeros(6)
    limits = np.array([2., 2., 2., 1.75, .19, 2.9])
    caps = np.full(6, 2.4)
    for i in range(600):
        lo, hi = coordinated_bounds(q+limits-.015, limits-q-.015, prior, caps, a, jerk, dt)
        target = np.array([0., 0., 0., 2.4, .6, -2.4]) * (1 if i < 300 else -1)
        prior = np.clip(prior + np.clip(target-prior, -a*dt, a*dt), lo, hi)
        output = filt.update(i*dt, prior, MIT_EXPIRY_S)
        q += .5*dt*(output+speed)
        speed = output
        brake = MitBrake(q, speed, a, jerk)
        stopped, _ = brake.sample(brake.duration)
        assert np.all(abs(stopped+MIT_EXPIRY_S*speed) < limits)
    assert q[3] < -1. and q[4] < -.1 and q[5] > 1.


def test_diagnostic_twist_agrees_for_arbitrary_frames():
    from scripts.task.common.servo.task_priority import signed_twist, tool_roll
    rng = np.random.default_rng(773)
    for start, end in zip(Rotation.random(50, random_state=rng), Rotation.random(50, random_state=rng)):
        target = np.r_[np.zeros(3), start.as_quat()]
        actual = np.r_[np.zeros(3), end.as_quat()]
        relative = (start.inv()*end).as_quat()
        angle = 2.*np.arctan2(relative[2], relative[3])
        expected = np.arctan2(np.sin(angle), np.cos(angle))
        np.testing.assert_allclose(tool_roll(target, actual), expected, atol=1e-12)
        np.testing.assert_allclose(signed_twist(start.as_matrix().T @ end.as_matrix()), expected, atol=1e-12)
