"""No graph or hardware. Exercise both the predictive layer and the final gate."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from scripts.task.servo_tracking.clearance import Clearance
from scripts.task.servo_tracking.roll_relief import RollRelief


CONFIG = dict(rate=100., joint_acceleration=1.5, command_timeout=.2, trajectory_horizon=.3,
              dls_rotation_weight=.25, control=dict(joint_jerk_limit=45., angular_speed=1.5))
NORMAL = np.array([0., 0., 0., 0., -.05, 0.])


def test_common_stop_limits_only_closing_speed():
    v = np.array([0., 0., 0., 0., .2, 0.])
    clearance = Clearance(.015, NORMAL)
    scale = clearance.approach_scale(v, v, CONFIG)
    assert 0. < scale < 1.
    assert clearance.approach_scale(v, np.ones(6), CONFIG) < scale
    assert clearance.approach_scale(-v, v, CONFIG) == 1.
    assert Clearance(.011, NORMAL).approach_scale(v, v, CONFIG) == 0.
    assert Clearance(.05, NORMAL).approach_scale(v, v, CONFIG) == 1.


def test_distance_gradient_in_nullspace_preserves_position_and_normal():
    # A zero roll component in the primary task allows relief at constant XYZ and +Z.
    v = np.array([.02, 0., 0., 0., 0., 0.])
    high = np.ones(6)
    relief = RollRelief()
    close = Clearance(.013, np.array([0., 0., 0., 0., 0., -.03]))
    def solve(request, gap):
        return relief.solve(request, np.eye(6), np.eye(3), -high, high, high, high, CONFIG, 1., gap)
    np.testing.assert_equal(solve(v, None), v)
    result = solve(v, close)
    assert relief.reason == 'avoiding'
    np.testing.assert_allclose(result[:5], v[:5], atol=1e-12)
    assert close.gradient @ result > 0.
    np.testing.assert_equal(solve(np.zeros(6), close), 0.)


def test_warning_permits_only_limited_retreat_and_rejects_unknown_geometry():
    v = np.array([0., 0., 0., 0., 1., 0.])
    for distance in (0., -.001, .025):
        with pytest.raises(ValueError):
            Clearance(distance, NORMAL).escape(-v)
    clearance = Clearance(.0094, NORMAL)
    np.testing.assert_equal(clearance.escape(v), 0.)
    np.testing.assert_allclose(clearance.escape(-v), -.1*v)


@pytest.mark.parametrize('real,code', [(True, 4), (False, 5), (False, 6), (False, -1)])
def test_no_warning_recovery_for_real_or_hard_stop(real, code):
    from scripts.task.servo_tracking.guard import Guard
    guard = NS(real=real, servo_code=code, connector=Mock())
    with pytest.raises(ValueError, match=f'Servo {code}'):
        Guard.forward_velocity(guard, None, np.zeros(6))
    guard.connector.sample.assert_not_called()


def test_guard_rejects_residual_inward_velocity_after_filter():
    from scripts.task.servo_tracking.guard import Guard
    guard = NS(real=False, servo_code=4, connector=Mock(), config=dict(CONFIG, joint_speed=2.4),
               velocity_stamp=10_000_000, velocity_origin_ns=0, velocity_filter=Mock(),
               get_clock=lambda: NS(now=lambda: NS(nanoseconds=20_000_000)), output=Mock())
    guard.connector.sample.return_value = Clearance(.0094, NORMAL)
    guard.velocity_filter.update.return_value = -NORMAL
    with pytest.raises(ValueError, match='无法安全退让'):
        Guard.forward_velocity(guard, NS(points=[NS(velocities=NORMAL)]), np.zeros(6))
    guard.output.publish.assert_not_called()


def test_drag_fit_uses_sample_times_and_drops_on_stop_or_reversal():
    from scripts.task.servo_tracking.cartesian_control import CartesianController, load_control_config
    controller = CartesianController(load_control_config(), smooth_marker=True)
    t = np.array([-.170, -.132, -.103, -.067, -.034, 0.])
    positions = .030*t + .5*.04*t**2
    for step, dt in zip(np.diff(positions), np.diff(t)):
        controller._target_intervals.append((np.r_[0., step, np.zeros(4)], dt))
    v, a = controller._marker_fit()
    np.testing.assert_allclose(v, [0., .030, 0.], atol=1e-10)
    np.testing.assert_allclose(a, [0., .04, 0.], atol=1e-10)
    for jump in [0., -.001, .01]:
        controller._target_intervals[-1] = (np.r_[0., jump, np.zeros(4)], .034)
        assert controller._marker_fit() is None


def test_probe_refreshes_outside_linearization_and_ignores_rigid_arm_motion():
    from scripts.task.servo_tracking.clearance import ConnectorProbe
    probe = ConnectorProbe.__new__(ConnectorProbe)
    probe.model = Mock()
    probe.model.evaluate.return_value = .013, NORMAL
    probe.anchor = probe.pending = probe.pool = None
    q = np.zeros(6)
    assert probe.sample(q).distance == .013
    q[:3] += .2
    q[4] = .001
    assert probe.sample(q).distance == pytest.approx(.01295)
    assert probe.model.evaluate.call_count == 1
    q[4] = .01
    probe.model.evaluate.return_value = np.nan, NORMAL
    with pytest.raises(ValueError):
        probe.sample(q)
