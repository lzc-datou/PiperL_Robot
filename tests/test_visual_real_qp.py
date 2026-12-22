"""Real D405 path, exercised without a ROS graph, driver, or camera."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from servo_tracking.core import load_config
from servo_tracking.task_priority import TaskPriority
from scripts.task.visual_servo.backend import VisualBackend
from scripts.task.visual_servo.constrained_control import VisualQP
from scripts.task.visual_servo.exposure_control import ExposureController
from scripts.task.visual_servo.geometry import settings, validate_control_mode, validate_real_predictive
from scripts.task.visual_servo.visibility import CornerMotion
from scripts.task.visual_servo.aruco_detector import RGBDProcessor
from scripts.task.visual_servo.observation import WorkpointMotion

CONFIG = Path(__file__).resolve().parents[1]/'scripts/task/visual_servo/config'
REAL = CONFIG/'combined_qp_real.yaml'
SIM = CONFIG/'combined_qp_sim.yaml'


def backend(path=REAL, **changes):
    visual = settings(path)
    config = load_config(visual['servo_config'], CONFIG/'control_velocity.yaml')
    config["control"].update(linear_acceleration=visual["linear_acceleration_mps2"],
                             angular_acceleration=np.deg2rad(visual["angular_acceleration_deg_s2"]))
    state = SimpleNamespace(visual=visual, config=config, mode='real', live_camera=False,
                            priority=TaskPriority(), model=Mock(), connector=Mock(),
                            velocity_servo=True, sim_image_input=False)
    vars(state).update(changes)
    VisualBackend.configure_visual_control(state)
    return state


def test_real_and_sim_select_same_control_with_independent_sensors():
    real = backend()
    sim = backend(SIM, mode='sim', sim_image_input=True)
    assert not any(key.startswith('sim_') for key in real.visual)
    assert real.visual['default_speed_scale'] == .1
    assert real.visual['distance_m'] == .15
    for b in (real, sim):
        assert isinstance(b.priority, VisualQP)
        assert isinstance(b.controller, ExposureController)
        assert b.controller.protect_reversals
        assert b.controller.config['gains']['feedforward_p']['orientation_gain'] == 2.5
        assert isinstance(b.corner_motion, CornerMotion)
    for key in ('mit_feedforward_gain', 'periodic_fit', 'adaptive_timing', 'limit_pursuit',
                'motion_normal_fit', 'roll_relief', 'max_age_compensation_s'):
        assert real.visual[key] == sim.visual[key]
    legacy = backend(CONFIG/'combined_follow.yaml')
    assert type(legacy.priority) is TaskPriority and legacy.corner_motion is None
    detector = RGBDProcessor(Mock(), real.visual, chess=False, sim=False)
    assert detector.detector.fit_edges and detector.frame == real.visual['frame']


@pytest.mark.parametrize('changes', [dict(velocity_servo=False), dict(priority=None),
                                     dict(sim_image_input=True), dict(connector=None),
                                     dict(live_camera=True)])
def test_real_qp_rejects_incomplete_or_mixed_stack(changes):
    with pytest.raises(ValueError):
        backend(**changes)


def test_sim_config_stays_sim_only_and_real_requires_calibration():
    with pytest.raises(ValueError):
        validate_control_mode(settings(SIM), 'real', True)
    with pytest.raises(ValueError):
        validate_real_predictive(settings(REAL), 'd405_connector', None)
    with pytest.raises(ValueError):
        validate_real_predictive(settings(REAL), 'none', 'unread.yaml')
    with pytest.raises(ValueError):
        validate_control_mode(settings(REAL), 'real', False)


@pytest.mark.parametrize('change', [dict(joint_solver='other'), dict(sim_servo='unified'),
                                    dict(tracking_response_s=.101), dict(tracking_response_s=True),
                                    dict(dynamic_view=False), dict(normal_gain=float('nan')),
                                    dict(roll_relief=False), dict(tracking_mode='center_only')])
def test_invalid_qp_profile_rejected_before_launch(tmp_path, change):
    raw = yaml.safe_load(REAL.read_text())
    raw.update(change)
    path = tmp_path/'invalid.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError):
        settings(path)


def test_real_braking_uses_encoder_interval_without_mock_knot_delay():
    state = backend()
    state.model.planning_joints.side_effect = lambda q, tolerance: q
    state.feedback = SimpleNamespace(received=101.)
    state.joint_velocity_anchor = None
    VisualBackend.observe_joint_velocity(state, 100., np.zeros(6))
    VisualBackend.observe_joint_velocity(state, 100.006, np.full(6, .0006))
    np.testing.assert_allclose(state.measured_joint_motion[0], .1)
    state.model.planning_joints.side_effect = ValueError('outside limits')
    VisualBackend.observe_joint_velocity(state, 100.012, np.zeros(6))
    assert state.measured_joint_motion is None


def test_real_exposure_estimate_matches_sim_on_same_samples():
    models = [WorkpointMotion(settings(path), adaptive=True) for path in (REAL, SIM)]
    for t in np.r_[np.arange(0., .5, .033), .71, .75, .78, 1.2]:
        pose = np.array([.3, .025*np.sin(3*t), .4])
        values = [motion.update(t, pose, pose, normal=np.array([0., 0., 1.])) for motion in models]
        np.testing.assert_allclose(values[0], values[1])
        np.testing.assert_allclose(models[0].acceleration, models[1].acceleration)
    np.testing.assert_array_equal(values[0][1], np.zeros(3))


def test_public_qp_entry_passes_real_calibration_and_guard_arguments(monkeypatch):
    import sys
    from scripts.task.visual_servo import run
    from scripts.task.servo_tracking import run as launcher
    from scripts.tools.tcp_calibration import session

    launch = Mock()
    clock = Mock(return_value='')
    monkeypatch.setattr('scripts.task.visual_servo.clock_health.preflight', clock)
    monkeypatch.setattr(launcher, 'main', launch)
    monkeypatch.setattr(run, 'load_camera_messages', Mock())
    monkeypatch.setattr(run, 'calibration', Mock(return_value=(None, None, {'directory': 'eye'})))
    monkeypatch.setattr(session, 'profile_from_file', lambda path: {'position_m': [0., -.054, .086]})
    argv = ['run.py', '--mode', 'real', '--config', str(REAL), '--velocity-servo', '--predictive',
            '--record-trial', '--effector-type', 'd405_connector', '--tcp-file', 'test.yaml',
            '--handeye-dir', 'eye']
    monkeypatch.setattr(sys, 'argv', argv)
    run.main()
    args = launch.call_args.args[0]
    visual = launch.call_args.kwargs['visual']
    assert args[:2] == ['--mode', 'real'] and '--predictive' in args and '--no-rviz' not in args
    assert Path(args[args.index('--control-config')+1]) == CONFIG/'control_velocity.yaml'
    assert visual['visual_config'] == str(REAL) and visual['handeye_dir'] == 'eye'
    assert visual['visual_record_trial'] == 'true' and visual['visual_tcp_file'].endswith('test.yaml')
    clock.assert_called_once_with()
    assert '--movej-rate-hz' not in args
    monkeypatch.setattr(sys, 'argv', argv+['--executor', 'movej', '--movej-rate-hz', '200'])
    run.main()
    movej_args = launch.call_args.args[0]
    assert launch.call_args.kwargs['visual']['visual_executor'] == 'movej'
    assert movej_args[movej_args.index('--movej-rate-hz')+1] == '200'
    monkeypatch.setattr(sys, 'argv', argv)
    launch.reset_mock()
    clock.side_effect = ValueError('检测到系统时间跳变')
    with pytest.raises(SystemExit):
        run.main()
    launch.assert_not_called()
    clock.side_effect = None
    for invalid in [argv+['--no-rviz'], argv+['--sim-input', 'image'],
                    argv+['--config', str(SIM)], [a for a in argv if a != '--predictive']]:
        monkeypatch.setattr(sys, 'argv', invalid)
        with pytest.raises(SystemExit):
            run.main()
        launch.assert_not_called()


def test_aruco_preview_does_not_queue_images_in_real_qp_backend():
    from sensor_msgs.msg import Image
    state = backend()
    state.source_subscriptions = []
    state.local_rgbd = False
    state.target_type = 'aruco'
    state.create_subscription = Mock()
    state.on_aruco_frame = state.on_camera_info = state.on_preview = Mock()
    VisualBackend.subscribe_source(state)
    assert state.create_subscription.call_count == 2
    assert all(call.args[0] is not Image for call in state.create_subscription.call_args_list)


def repeated_plate():
    target = np.array([.092, 0., 0., 0., 0., 0., 1.])
    return SimpleNamespace(approved_revision=79, revision=79, valid_revision=79, valid=True,
                           approved_target=target, target=target.copy(), nearby_revision=-1,
                           frozen_revision=None, ik_wait_reason='', boundary='', waiting_frame=False,
                           active=True, guard_state='running', approval_exposure=100.,
                           approved_sample_time=10., approved_target_time=10.06, clock_s=lambda: 100.3,
                           fresh=lambda: True, approval_fresh=lambda: True, visual=dict(max_age_s=.22))


@pytest.mark.parametrize('delay', [.045, .060, .080])
def test_same_plate_at_92mm_renews_evidence_without_changing_ik(monkeypatch, delay):
    state = repeated_plate()
    controller = backend().controller
    assert controller.config['tracking_response_s'] == .065
    actual = state.target.copy()
    actual[0] = 0.
    state.clock_s = lambda: now+90.
    monkeypatch.setattr('scripts.task.visual_servo.backend.time.monotonic', lambda: now)
    for i in range(120):
        now = 10.1+i*.01
        exposure = 100.+np.floor((now-10.-delay)*30.)/30.
        VisualBackend.refresh_verified_sample(state, exposure, exposure-90.+delay)
        velocity = controller.update(state.target, actual, now, state.approved_sample_time, .5,
                                     measured_target_velocity=np.zeros(3), received_time=state.approved_target_time)
        assert velocity[0] > 0. and state.approved_revision == 79
    assert state.approval_exposure > 101.


@pytest.mark.parametrize('change', [dict(approved_revision=78), dict(valid_revision=-1), dict(valid=False),
    dict(nearby_revision=79), dict(frozen_revision=79), dict(boundary='J4'), dict(ik_wait_reason='pending'),
    dict(active=False), dict(guard_state='holding'), dict(waiting_frame=True), dict(fresh=lambda: False),
    dict(approval_fresh=lambda: False), dict(target=np.ones(7)), dict(approval_exposure=100.25)])
def test_no_reviving_unverified_or_stale_goal(monkeypatch, change):
    state = repeated_plate()
    vars(state).update(change)
    monkeypatch.setattr('scripts.task.visual_servo.backend.time.monotonic', lambda: 10.3)
    VisualBackend.refresh_verified_sample(state, 100.24, 10.29)
    assert state.approved_sample_time == 10.


def test_still_plate_feedback_only_until_original_deadline():
    ctrl = backend().controller
    target = repeated_plate().target
    actual = target.copy()
    actual[0] = 0.
    for now in (1.17, 1.19, 1.22):
        ctrl.update(target, actual, now, 1., .5, received_time=1.04,
                    measured_target_velocity=np.zeros(3), static_valid_until=1.22)
        assert not np.any(ctrl.tracking_feedforward)
        assert (ctrl.desired_twist[0] > 0.) == (now < 1.22)


@pytest.mark.parametrize('acceleration', [1.5, 3.0])
def test_wrist_crosses_zero_with_calibrated_offset_and_respects_slew(acceleration):
    from servo_tracking.core import RobotModel
    from tests.visual_servo_kinematics import URDF
    from scripts.task.visual_servo.roll_relief import RollRelief
    model = RobotModel(URDF.read_text(), tip='link6', tip_offset=[.002877, -.054, .086246, 0., 0., 0.])
    b = backend()
    b.config['joint_acceleration'] = acceleration
    qp = b.priority
    limits = np.ones(6)
    relief = RollRelief()
    for j5 in np.linspace(-4., 4., 101):
        q = np.deg2rad([-5., 98., -90., 111., j5, -108.])
        velocity = qp.solve_visual(model.jacobian(q), np.array([.015, -.02, .01, 0., .03, 0.]),
            model.pose(q), -limits, limits, (q-model.lower, model.upper-q), b.config, .52, .01,
            relief, None, None, None)
        assert qp.metrics['state'] == 'solved' and np.isfinite(velocity).all()
        assert np.max(abs(velocity-qp.previous)) <= acceleration * .01 + 1e-7
        qp.previous = velocity


@pytest.mark.parametrize('sign', [-1., 1.])
def test_wrist_taper_keeps_inward_motion_available(sign):
    b = backend()
    qp = b.priority
    limits = np.ones(6)
    room = [limits.copy(), limits.copy()]
    room[int(sign > 0)][3] = .005
    jac = np.eye(6)
    def solve(direction):
        return qp.solve_visual(jac, np.array([0., 0., 0., direction*.25, 0., 0.]),
            np.r_[np.zeros(6), 1.], -limits, limits, room, b.config, .52, .01, None, None, None, None)
    outward = solve(sign)
    assert qp.metrics['proactive_limit'] and .0 < sign*outward[3] <= .000051
    assert sign*solve(-sign)[3] < -.014


def test_prediction_displacement_uses_actual_achieved_twist_and_elapsed_time():
    controller = backend().controller
    assert controller.prediction_gain is None
    controller.prediction_gain = 10.
    controller._command_history.extend([(1., np.ones(6)), (1.012, np.ones(6))])
    controller.accept_velocity(np.full(6, 2.))
    np.testing.assert_allclose(controller.pending_displacement(1.02, .015), .007 + 2*.008)
    assert controller.pending_displacement(1.02, .030) is None
    assert controller.pending_displacement(1.012, .01) is None
    assert controller.pending_displacement(1.3, .01) is None
    controller.reset()
    assert controller.pending_displacement(1.03, .01) is None


def test_prediction_trial_never_enabled_in_real_mode():
    with pytest.raises(ValueError):
        validate_control_mode(dict(settings(REAL), sim_prediction_gain=10.), 'real', True)
