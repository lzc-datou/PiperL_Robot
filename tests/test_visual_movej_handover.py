"""Offline Guard, socket and panel tests. No ROS graph or CAN devices."""
from concurrent.futures import Future
import fcntl
import os
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest
from rclpy.time import Time

from scripts.task.servo_tracking.core import JOINTS, FreshJoints
from scripts.task.servo_tracking.guard import Guard
from scripts.task.servo_tracking.run import visual_panel_environment
from scripts.task.servo_tracking.stop_observer import StopObserver
from scripts.task.visual_servo.movej_handover import MoveJHandover
from scripts.tools.control_panel.backend import Backend
from scripts.tools.control_panel.core import COMMANDS
from scripts.tools.gamepad_control.panel_link import VISUAL_SESSION


def sample(g, *, ctrl='2', teach='2', mode='1', enabled=True, err='0', delta=0., age=0.):
    stamp = time.time()-age
    def status(name, **values):
        return NS(name=name, hardware_id='fake:'+name, level=0, OK=0,
                  values=[NS(key=k, value=v) for k, v in values.items()])
    def diag(items):
        return time.monotonic(), NS(header=NS(stamp=Time(seconds=stamp).to_msg()), status=items)
    g.diagnostics = dict(arm=diag([status('arm', arm_status='0', ctrl_mode=ctrl, teach_status=teach,
                                          mode_feedback=mode, err_status=err)]),
                         motor=diag([status(j, enabled=str(enabled).lower()) for j in JOINTS]))
    g.feedback.update(JOINTS, [delta, 1.157, -.425, -.067, -.045, .1], stamp)
    g.heartbeat = time.monotonic()


def guard(token=None):
    g = Guard.__new__(Guard)
    g.config = dict(fast_mode=False, can_port='fake', hold_joint_stability=.003,
                    feedback_timeout=.25, zero_feedback_tolerance=.001)
    g.real = g.visual_mode = g.movej = g.closed = True
    g.mit_only = g.gamepad_mode = g.action_active = g.stop_has_been_requested = False
    g.hold_pending = g.stop_confirmed = False
    g.closing = g.stop_future = g.velocity_filter = None
    g.feedback, g.stop_observer = FreshJoints(), StopObserver()
    g.get_logger = Mock()
    g.epoch = g.stop_generation = 0
    g.state = 'idle'
    g.gate, g.hold, g.output, g.pause_servo, g.model, g.driver_output = [Mock() for _ in range(6)]
    g.model.planning_joints.side_effect = lambda q, tolerance: q
    g.hold.call_async.return_value = Future()
    g.pause_servo.call_async.return_value = Future()
    g.output.get_subscription_count.return_value = 1
    g.driver_output.get_subscription_count.return_value = 1
    g.get_namespace = lambda: '/piper_servo'
    g.get_subscriptions_info_by_topic = lambda topic: [
        NS(node_name='agx_arm_ctrl_single_node', node_namespace=g.get_namespace())]
    g.count_publishers = lambda topic: int(topic != 'control/mit_reference')
    g.joint = Mock()
    g.joint.has_unresolved_actions.return_value = False
    g.joint.can_plan.return_value = True
    g.handover = MoveJHandover(g, StopObserver(), token)
    sample(g)
    for dt in (.35, .2, .1, 0.):
        g.handover.stationary.observe(g.feedback.stamp-dt, time.monotonic()-dt, g.feedback.q)
    return g


def start(g):
    return g.vision_motion(NS(enable=True, commit=False, stop_generation=g.stop_generation), NS(success=False))


def test_takeover_waits_for_new_can_and_feedback_then_only_prepares():
    g = guard()
    with pytest.raises(ValueError, match='未就绪'):
        g.health()  # Active forwarding still rejects ctrl_mode=2.
    assert start(g).success and start(g).success and g.state == 'takeover'
    g.hold.call_async.assert_called_once()
    g.hold.call_async.return_value.set_result(NS(success=True))
    g.tick()
    g.tick()
    assert g.state == 'takeover'
    sample(g)
    g.tick()
    assert g.state == 'takeover'
    sample(g, ctrl='1')
    g.tick()
    assert g.state == 'pausing'
    g.pause_servo.call_async.assert_called_once()
    g.gate.call_async.assert_not_called()
    g.driver_output.publish.assert_not_called()


@pytest.mark.parametrize('change', [dict(teach='1'), dict(teach='6'), dict(mode='6'),
                                    dict(enabled=False), dict(err='1'), dict(age=1.)])
def test_unsafe_takeover_never_requests_hold(change):
    g = guard()
    sample(g, **change)
    assert not start(g).success
    g.hold.call_async.assert_not_called()
    g.gate.call_async.assert_not_called()


@pytest.mark.parametrize('case', ['drift', 'timeout', 'cancel', 'refused', 'teaching', 'conflict'])
def test_takeover_abort_and_late_ack_never_open(case):
    g = guard()
    assert start(g).success
    future = g.stop_future
    if case == 'drift':
        sample(g, delta=.005)
    elif case == 'timeout':
        g.stage_time -= 3.
    elif case == 'cancel':
        g.stop('取消')
    elif case == 'refused':
        future.set_result(NS(success=False, message='disabled'))
    elif case == 'teaching':
        sample(g, teach='1')
    else:
        g.action_active = True
    g.tick()
    if not future.done():
        future.set_result(NS(success=True))
    sample(g, ctrl='1')
    g.tick()
    assert g.state == ('idle' if case == 'cancel' else 'fault')
    g.hold.call_async.assert_called_once()
    assert all(not c.args[0].data for c in g.gate.call_async.call_args_list)
    g.driver_output.publish.assert_not_called()


@pytest.fixture
def pair(tmp_path):
    path = tmp_path/f'piper_can_{os.getuid()}_fake.lock'
    with path.open('a') as lease, patch('scripts.tools.control_panel.backend.Path', return_value=tmp_path):
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with visual_panel_environment(lease) as env:
            g = guard(env[VISUAL_SESSION])
            panel = Backend('fake', discover=False)
            panel.connected, panel.transport = True, Mock()
            try:
                assert panel.snapshot()['visual_owner']
                yield g, panel
            finally:
                panel.close()
                g.handover.close()
        assert path.read_text() == ''


def until(g, panel, done, *, enabled=False):
    deadline = time.monotonic()+1.
    while not done():
        assert time.monotonic() < deadline, list(panel.events.queue)
        sample(g, enabled=enabled)
        panel.snapshot()
        g.handover.panel_tick(time.monotonic())
        time.sleep(.003)


def test_locked_visual_enable_once_and_require_confirmation(pair):
    g, panel = pair
    panel.submit('enable')
    panel.submit('enable')
    until(g, panel, lambda: g.handover.enabling and g.handover.panel.sent_at)
    assert panel.busy and not start(g).success
    until(g, panel, lambda: not panel.busy, enabled=True)
    assert '已确认' in panel.events.queue[-1]
    panel.transport.send_frame.assert_called_once_with(*COMMANDS['enable'])
    g.hold.call_async.assert_not_called()
    g.gate.call_async.assert_not_called()


@pytest.mark.parametrize('case', ['moving', 'teaching', 'running', 'gate', 'home', 'reset', 'lost'])
def test_lock_never_bypassed(pair, case):
    g, panel = pair
    if case == 'moving':
        g.handover.stationary.reset()
    elif case == 'running':
        g.state = 'running'
    elif case == 'gate':
        g.closed = False
    elif case == 'teaching':
        g.drive_snapshot = Mock(return_value=dict(g.drive_snapshot(), teach_status='1'))
    elif case == 'lost':
        g.handover.close()
    panel.submit(case if case in ('home', 'reset') else 'enable')
    until(g, panel, lambda: not panel.busy)
    panel.transport.send_frame.assert_not_called()
    panel.emergency_stop()
    panel.transport.send_frame.assert_called_once_with(*COMMANDS['stop'])


def test_normal_movej_does_not_take_over():
    g = guard()
    sample(g, ctrl='1')
    assert start(g).success and g.state == 'pausing'
    g.hold.call_async.assert_not_called()
    g.gate.call_async.assert_not_called()


def test_expired_enable_does_not_retry(pair):
    g, panel = pair
    panel.submit('enable')
    until(g, panel, lambda: g.handover.enabling and g.handover.panel.sent_at)
    g.handover.panel.started -= 3.
    until(g, panel, lambda: not panel.busy)
    assert '未确认' in panel.events.queue[-1]
    panel.transport.send_frame.assert_called_once_with(*COMMANDS['enable'])
    g.gate.call_async.assert_not_called()


def test_stop_before_grant_cancels_panel_enable(pair):
    g, panel = pair
    panel.submit('enable')
    panel.emergency_stop()
    until(g, panel, lambda: not panel.busy)
    panel.transport.send_frame.assert_called_once_with(*COMMANDS['stop'])
    panel.submit('enable')
    assert '退出视觉伺服' in panel.events.queue[-1]


@pytest.mark.parametrize('kind', ['arm', 'motor'])
def test_takeover_requires_current_matching_diagnostics(kind):
    g = guard()
    g.diagnostics[kind][1].status[-1].hardware_id = 'another:6'
    assert not start(g).success
    g.hold.call_async.assert_not_called()
