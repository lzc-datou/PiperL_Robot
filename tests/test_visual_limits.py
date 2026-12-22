"""No ROS graph or hardware needed."""
import numpy as np
import pytest
import yaml

from scripts.task.visual_servo.geometry import settings, validate_control_mode
from tests.visual_limits_batch import FACTORS, prepare
from tests.visual_limits_report import endpoint_metrics, feedback_metrics


@pytest.mark.parametrize('group', FACTORS)
def test_limits_matrix(tmp_path, group):
    path = prepare(tmp_path,group,'stress')
    cfg = settings(path)
    validate_control_mode(cfg,'sim',True)
    for mode in ('real','live-sim'):
        with pytest.raises(ValueError):
            validate_control_mode(cfg,mode,True)
    speed, tcp, joint = FACTORS[group]
    servo = yaml.safe_load((tmp_path/'servo.yaml').read_text())
    control = yaml.safe_load((tmp_path/'velocity.yaml').read_text())
    assert cfg['sim_scenario']=='combined' and cfg['sim_replay']['noise_scale']==1.
    assert cfg['sim_replay']['drop_probability']==.03 and cfg['roll_relief']
    assert cfg['linear_speed_mps']==control['linear_speed']==.30*speed
    assert control['angular_speed']==1.50*speed
    assert cfg['linear_acceleration_mps2']==.55*tcp
    assert cfg['angular_acceleration_deg_s2']==65*tcp
    assert servo['joint_acceleration']==1.5*joint
    assert servo['joint_speed']==2.4 and control['joint_jerk_limit']==45


def test_irregular_samples_and_known_jerk():
    t = np.cumsum(np.tile([.008,.012,.01],35))
    velocity = 1.5*t[:,None]**2*np.ones(6)
    assert endpoint_metrics(t,velocity)['ref_j_rms']==pytest.approx(3.)
    t = np.arange(101)*.01
    t = np.insert(t,50,t[50])
    q = .5*t[:,None]**3*np.ones(6)
    assert feedback_metrics(t,q,1.)['fb_j_rms']==pytest.approx(3.)
    with pytest.raises(ValueError):
        endpoint_metrics(t,q)
    with pytest.raises(ValueError):
        feedback_metrics(t[:-5],q[:-5],1.)


def test_current_visual_joint_limits_and_legacy_guard_window():
    from scripts.task.servo_tracking.core import joint_speed_limits, load_config
    from scripts.task.servo_tracking.joint_velocity import JointVelocityFilter
    from tests.visual_s2r import CONFIG

    for name in ('combined_qp_real.yaml', 'low_latency_real.yaml', 'sim_realistic.yaml'):
        visual = settings(CONFIG / name)
        servo = load_config(visual['servo_config'], CONFIG / 'control_velocity.yaml')
        limits = np.deg2rad([180., 195., 180., 225., 225., 225.])
        for scale in (1., visual['default_speed_scale']):
            np.testing.assert_allclose(joint_speed_limits(servo, scale), scale * limits)
        assert servo['joint_acceleration'] == 3.
        assert visual['joint_filter'] == ('boxcar' if name == 'combined_qp_real.yaml' else 'bounded')
        assert servo['control']['joint_jerk_limit'] == 45.
        filt = JointVelocityFilter(servo['joint_acceleration'], servo['control']['joint_jerk_limit'])
        assert filt.window == pytest.approx(2 / 15)
