"""Pure Guard dispatch checks. No ROS node, device or CAN connection."""
import argparse
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.time import Time

from scripts.task.servo_tracking.cartesian_control import load_control_config, validate_control_config
from scripts.task.servo_tracking.guard import Guard
from scripts.task.servo_tracking.joint_velocity import movej_position
from scripts.task.servo_tracking.run import configure_tracking


def config(executor='movej', fast=False):
    path = Path(__file__).resolve().parents[1]/'scripts/task/visual_servo/config/control_velocity.yaml'
    cfg = dict(rate=100, joint_speed=.5, joint_acceleration=1.5, zero_feedback_tolerance=0.,
               control=load_control_config(path), fast_mode=fast)
    configure_tracking(argparse.ArgumentParser(), NS(mode='sim', predictive=True), cfg,
                       visual={'visual_executor': executor})
    cfg['control'] = validate_control_config(cfg['control'])
    return cfg


def test_control_profiles():
    a, b = config()['control'], config('mit')['control']
    assert a['joint_command_mode'] == 'movej_tracking'
    assert b['joint_command_mode'] == 'mit_tracking'
    assert a['mit_kp'] is a['mit_kd'] is None
    assert b['mit_kp'] and b['mit_kd']
    assert a == dict(b, joint_command_mode='movej_tracking', mit_kp=None, mit_kd=None)
    assert all(a[k] for k in ('adaptive_estimator', 'acceleration_feedforward', 'hierarchical_ik'))
    with pytest.raises(SystemExit):
        config(fast=True)
    with pytest.raises(ValueError):
        validate_control_config(dict(a, joint_jerk_limit=None))


def test_millidegrees_round_inward_at_limits():
    limit = np.deg2rad([.0028]*6)
    q = np.array([1.,-1.,.6,-.6,0.,0.])*limit
    out = movej_position(q, -limit, limit)
    np.testing.assert_allclose(np.rad2deg(out)*1000, [2,-2,2,-2,0,0])
    for bad in (q*2, [np.nan]*6, q[:5]):
        with pytest.raises(ValueError):
            movej_position(bad, -limit, limit)


def guard(real):
    times = iter(range(1, 1_000_000_000, 10_000_000))
    clock = NS(now=lambda: Time(nanoseconds=next(times)))
    g = NS(movej=True, real=real, visual_mode=True, config=config(), get_clock=lambda: clock,
           velocity_stamp=None, servo_code=0, velocity_filter=Mock(), output=Mock(), driver_output=Mock(),
           velocity_out=Mock(), trajectory_tail=Mock(), count_publishers=lambda t: int(t=='control/joint_states'),
           model=NS(lower=-np.ones(6), upper=np.ones(6), check_joints=lambda q: q,
                    planning_joints=lambda q, tol: q))
    g.get_namespace = lambda: '/piper_servo'
    g.get_subscriptions_info_by_topic = lambda topic: [
        NS(node_name='agx_arm_ctrl_single_node', node_namespace=g.get_namespace())]
    g.driver_output.get_subscription_count.return_value = 1
    g.velocity_filter.update.return_value = np.full(6, .0002)
    return g


@pytest.mark.parametrize('real', [True, False])
def test_position_only_sub_lsb_accumulation(real):
    g = guard(real)
    msg = NS(points=[NS(velocities=[.0002]*6)])
    for _ in range(10):
        Guard.forward_velocity(g, msg, np.zeros(6))
    active, inactive = (g.driver_output, g.velocity_out) if real else (g.velocity_out, g.driver_output)
    inactive.publish.assert_not_called()
    packet = active.publish.call_args.args[0]
    assert not packet.velocity and not packet.effort
    assert packet.header.stamp.nanosec > 0
    assert g.output.publish.call_args.args[0].header.stamp == packet.header.stamp
    np.testing.assert_allclose(g.velocity_position, .000019)
    np.testing.assert_allclose(np.rad2deg(packet.position)*1000, 1.)
    assert list(packet.position) == list(g.output.publish.call_args.args[0].points[0].positions)
    np.testing.assert_allclose(g.trajectory_tail.publish.call_args.args[0].velocity, .0002)
    with pytest.raises(ValueError, match='跟随误差'):
        Guard.forward_velocity(g, msg, np.ones(6)*.3)
    assert active.publish.call_count == 10


def test_conflicting_mit_or_disconnected_driver_blocks_movej():
    g = guard(True)
    for connected, conflict in [(1, True), (0, False)]:
        g.driver_output.get_subscription_count.return_value = connected
        g.count_publishers = lambda topic: int(topic=='control/joint_states' or conflict)
        with pytest.raises(ValueError, match='未独占'):
            Guard.forward_velocity(g, None, np.zeros(6))
    g.driver_output.publish.assert_not_called()
    g.output.publish.assert_not_called()


def test_official_driver_movej_dispatch_without_can():
    from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
    from scripts.task.servo_tracking.core import JOINTS

    g = guard(True)
    start = np.array([0., .2, -.5, .3, .8, 0.])
    Guard.forward_velocity(g, NS(points=[NS(velocities=[.01]*6)]), start)
    packet = g.driver_output.publish.call_args.args[0]
    driver = NS(agx_arm=Mock(), arm_joint_names=JOINTS, fast_mode=False)
    AgxArmRosNode._control_arm_joints(driver, dict(zip(packet.name, packet.position)))
    driver.agx_arm.move_j.assert_called_once_with(list(packet.position))
    driver.agx_arm.move_js.assert_not_called()
    driver.agx_arm.move_mit.assert_not_called()


def test_movej_diagnostics_reject_mit_feedback():
    import time
    from scripts.task.servo_tracking.core import JOINTS
    g = guard(True)
    g.feedback = Mock()
    g.feedback.get.return_value = np.zeros(6)
    g.config['feedback_timeout'] = .1
    g.model.check_feedback = Mock()
    def status(name, **kv):
        return NS(name=name, level=0, OK=0, values=[NS(key=k, value=v) for k,v in kv.items()])
    def diag(items):
        return time.monotonic(), NS(header=NS(stamp=Time(seconds=time.time()).to_msg()), status=items)
    g.diagnostics = dict(motor=diag([status(j, enabled='true') for j in JOINTS]))
    for mode in ('6', '1'):
        g.diagnostics['arm'] = diag([status('arm', ctrl_mode='1', mode_feedback=mode,
                                            arm_status='0', teach_status='0')])
        if mode == '6':
            with pytest.raises(ValueError, match='CAN MoveJ'):
                Guard.health(g)
        else:
            np.testing.assert_array_equal(Guard.health(g), np.zeros(6))


def test_movej_response_uses_positions_and_marks_estimated_rates(tmp_path):
    import json
    from scripts.task.visual_servo.response_report import endpoint_delay
    t = np.arange(300)*.01
    q = np.sin(t[:,None]*np.arange(1., 7.))
    (tmp_path/'configuration.json').write_text(json.dumps(dict(mode='sim',joint_command_mode='movej_tracking')))
    records = [dict(topic='control/movej_reference',stamp=s,positions=p.tolist(),velocities=None)
               for s,p in zip(t,q)]
    (tmp_path/'execution_endpoint.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    result = endpoint_delay(tmp_path,t,q,t,np.gradient(q,.01,axis=0),np.zeros(len(t)))
    assert set(result) == {'jog_to_movej','movej_to_feedback'}
    assert result['movej_to_feedback']['J1']['delay_ms'] == 0


def test_200hz_movej_uses_guard_filter_clock_and_stops_on_gap():
    from scripts.task.common.servo.joint_velocity import BoundedVelocityFilter
    parser = argparse.ArgumentParser()
    args = NS(mode='real', predictive=True, no_rviz=False, effector_type='d405_connector', movej_rate_hz=200)
    visual = dict(visual_executor='movej', visual_tcp_file='mock_tcp', handeye_dir='mock_eye')
    g = guard(True)
    cfg = g.config
    acceleration, jerk = cfg['joint_acceleration'], cfg['control']['joint_jerk_limit']
    configure_tracking(parser, args, cfg, visual)
    assert cfg['rate'] == 200. and cfg['control']['joint_command_mode'] == 'movej_tracking'
    assert cfg['joint_acceleration'] == acceleration and cfg['control']['joint_jerk_limit'] == jerk
    assert not cfg['fast_mode'] and cfg['control']['mit_kp'] is None
    for rejected in (dict(visual, visual_executor='mit'), dict(visual, handeye_dir='')):
        with pytest.raises(SystemExit):
            configure_tracking(parser, args, config('mit'), rejected)
    g.velocity_filter = BoundedVelocityFilter(acceleration, jerk)
    stamps = iter([i*5_000_000 for i in range(101)]+[900_000_000])
    g.get_clock = lambda: NS(now=lambda: Time(nanoseconds=next(stamps)))
    feedback = np.array([0., .2, -.45, .3, .8, 0.])
    request = NS(points=[NS(velocities=[.05]*6)])
    for _ in range(101):
        Guard.forward_velocity(g, request, feedback)
        packet = g.driver_output.publish.call_args.args[0]
        assert not packet.velocity
        feedback = np.array(packet.position)
    assert .01 < feedback[0] < .025
    with pytest.raises(ValueError, match='间隔超时'):
        Guard.forward_velocity(g, request, feedback)
    assert g.driver_output.publish.call_count == 101
    g.velocity_out.publish.assert_not_called()


@pytest.mark.parametrize('count,namespace', [(0, '/piper_servo'), (2, '/piper_servo'), (1, '/other')])
def test_recorder_cannot_substitute_for_unique_movej_driver(count, namespace):
    g = guard(True)
    peers = [NS(node_name='servo_backend', node_namespace=g.get_namespace())]
    peers += [NS(node_name='agx_arm_ctrl_single_node', node_namespace=namespace)]*count
    g.get_subscriptions_info_by_topic = lambda topic: peers
    g.driver_output.get_subscription_count.return_value = len(peers)
    with pytest.raises(ValueError, match='官方驱动'):
        Guard.forward_velocity(g, None, np.zeros(6))
    g.driver_output.publish.assert_not_called()
    g.output.publish.assert_not_called()
