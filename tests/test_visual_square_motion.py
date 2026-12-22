import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from scripts.task.visual_servo.clock_health import exposure_monotonic
from scripts.task.visual_servo.square_motion import square_axis, SquareMotion
from scripts.task.visual_servo.response_report import audit_ticks


def test_source_age_never_gets_younger_on_rollback():
    t = exposure_monotonic(100., 10., 100.08, 10.)
    assert t == pytest.approx(9.92)
    assert exposure_monotonic(100., 10., 100.02, 10.03, t) == t
    assert exposure_monotonic(100., 10., 100.6, 10.03, t) < t
    assert exposure_monotonic(100., 10., 100., 11.) == 10.


def test_dual_clock_and_conflict_audit():
    assert audit_ticks([])['max_clock_delta_ms'] is None
    data = [dict(command_stamp=100+t, tick_monotonic_s=m) for t, m in [(0,0), (.01,.01), (.48,.02)]]
    data[-1]['task_priority'] = dict(solver='joint_qp', bounds=dict(
        effective_min=[0, .3], effective_max=[1, .2], delta=.015))
    audit = audit_ticks(data)
    assert audit['clock_anomalies'] == 1 and audit['max_clock_delta_ms'] == pytest.approx(460)
    assert audit['conflicts'][0]['joint'] == 2


def test_orientation_from_rays_rejects_degenerate_or_inconsistent_planes():
    r = Rotation.from_euler('xyz', [.18, -.52, .2]).as_matrix()
    corners = np.array([[-1,-1,0], [1,-1,0], [1,1,0], [-1,1,0]])*.03@r.T+[0,0,.20]
    n = r[:,2]
    rays = corners * np.array([.96, .99, 1.01, 1.03])[:,None]
    np.testing.assert_allclose(square_axis(rays, n), n, atol=1e-12)
    for bad in [None, np.ones((4,3)), -rays, np.full_like(rays, np.nan)]:
        assert square_axis(bad, n) is None
    assert square_axis(rays, -n) is None


def test_independent_tilt_and_translation_reset_on_gap():
    model = SquareMotion()
    for t in np.arange(0, 1, 1/30):
        data = model.update(t, np.array([.01, .03, .2]), np.array([np.sin(.2*t),0,np.cos(.2*t)]))
    p, v, a, n, slope, bend = data
    assert not np.any(v) and not np.any(a)
    assert np.linalg.norm(slope) > .12 and abs(n@slope) < 1e-8
    assert model.update(2., p, n) is None


def test_unknown_step_budget():
    from tests.visual_latency_budget import step_budget
    budget = step_budget(24., 275., .09)
    assert budget['latency_budget_ms'] == pytest.approx(81.36363636)
    assert budget['ideal_lag_mm'] > 3.
    with pytest.raises(ValueError):
        step_budget(24., 275., -.01)


def test_rest_requires_dwell_and_releases_on_tilt():
    m = SquareMotion()
    p = np.array([.1, -.2, .3])
    for i in range(16):
        m.update(i/30, p, np.array([0., 0., 1.]))
        if i < 7:
            assert m.anchor is None
    assert m.anchor is not None
    for i in range(16, 26):
        m.update(i/30, p, Rotation.from_rotvec([0, (i-15)*.007, 0]).apply([0,0,1]))
    assert m.anchor is None


def test_real_rejects_square_and_no_baseline_contamination():
    from scripts.task.visual_servo.geometry import settings, validate_control_mode
    from tests.visual_s2r import CONFIG, profile
    cfg = settings(CONFIG/'combined_qp_real.yaml')
    with pytest.raises(ValueError):
        validate_control_mode(dict(cfg, square_motion=True), 'real', True)
    assert not profile('baseline')['square_motion']


def test_preview_keeps_hard_interval_and_infeasible_brake():
    from tests.test_visual_joint_qp import VisualQP, solve
    qp = VisualQP()
    qp.preview_braking = True
    qp.previous = np.array([.05,0.,0.,0.,0.,0.])
    step = solve(qp, [.1, 0., 0., 0., 0., 0.])
    assert abs(step[0]-.05) <= .0150001
    step = solve(qp, [.1, 0., 0., 0., 0., 0.], lower=np.r_[.08, -np.ones(5)])
    assert qp.metrics['state'] == 'brake' and not np.any(step)


def test_correlated_center_preserves_quiet_axes_and_resets_after_loss():
    motion = SquareMotion(correlated=True)
    n = np.array([0., 0., 1.])
    for t in np.arange(100)/30:
        sample = motion.update(t, np.array([.02*t, .1, .2]), n)
    p, v, a, *_ = sample
    assert .012 < v[0] < .027
    np.testing.assert_allclose(v[1:], 0., atol=1e-10)
    assert motion.update(4., p, n) is None
