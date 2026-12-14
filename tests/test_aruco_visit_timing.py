"""Ordering regressions using ROS messages without starting a node or opening hardware."""
from collections import deque
from concurrent.futures import Future
import json
from types import SimpleNamespace
import time
import unittest

import numpy as np
from unittest.mock import Mock, patch

from scripts.task.aruco_board_visit.camera import GlobalCamera, LatestDetection
from scripts.task.aruco_board_visit.motion import VisitNode
from scripts.task.aruco_board_visit.planning import Planner


class VisitTiming(unittest.TestCase):
    def test_prepared_advance_waits_for_guard_to_confirm_stop(self):
        request = SimpleNamespace(kind='advance')
        segment = SimpleNamespace(request=request)
        status = dict(state='joint_done', gate_closed=True, can_plan=True, stop_requested=True,
                      stop_generation=5, stop_confirmed=False)
        node = SimpleNamespace(active=True, mandatory_plan=request, guard_status=status,
                               admit=Mock(), execute=Mock(), pending_dispatch=None)
        node.can_handoff = lambda: VisitNode.can_handoff(node)
        VisitNode.foreground_done(node, request, segment, '')
        _, started = node.pending_dispatch
        VisitNode.dispatch_foreground(node, started+.1)
        node.execute.assert_not_called()
        self.assertIsNotNone(node.pending_dispatch)
        with self.assertRaisesRegex(ValueError, 'advance 交接超时'):
            VisitNode.dispatch_foreground(node, started+4.1)
        status['stop_confirmed'] = True
        VisitNode.dispatch_foreground(node, started+.2)
        node.execute.assert_called_once_with(segment)
        self.assertIsNone(node.pending_dispatch)

    def test_pending_ik_only_continues_to_verified_step_on_current_segment(self):
        from scripts.task.aruco_board_visit.motion import waypoint_on_approach
        actual = np.array([0., 0., 0., 0., 0., 0., 1.])
        target = actual.copy()
        target[0] = .020
        for x, y, expected in ((.010, 0., True), (.010, .006, False),
                               (-.003, 0., False), (.025, 0., False)):
            verified = actual.copy()
            verified[:2] = x, y
            self.assertEqual(waypoint_on_approach(actual, verified, target), expected)
        verified = actual.copy()
        verified[3:] = [0., 0., np.sin(.1), np.cos(.1)]
        self.assertFalse(waypoint_on_approach(actual, verified, target))

    def test_local_velocity_checks_stop_position_with_real_joint_limiter(self):
        q = np.zeros(6)
        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        speed = np.array([.02, 0., 0., 0., 0., 0.])
        model = SimpleNamespace(lower=q-1., upper=q+1., jacobian=lambda _: np.eye(6))
        node = SimpleNamespace(scale=.5, controller=Mock(), approved=pose, goal_pose=pose,
                               feedback=SimpleNamespace(stamp=1.), tcp_camera=np.eye(4),
                               config=dict(command_timeout=.1, joint_acceleration=1., joint_margin=.01,
                                           control=dict(linear_acceleration=.35, angular_acceleration=1.)),
                               settings=dict(vision_timeout_s=.33, view_margin_px=10.),
                               path_joints=q[None, :], model=model,
                               projection=lambda: SimpleNamespace(margin=lambda _: 20.))
        board = SimpleNamespace(corners=np.zeros((4, 3)))
        node.controller.update.return_value = speed.copy()
        with patch('scripts.task.aruco_board_visit.motion.damped_joint_velocity', return_value=speed):
            for offset, expected in ((0., speed), (.1, q)):
                node.path_joints = q[None, :] + offset
                result = VisitNode.local_velocity(node, q, pose, board, .01, 1.)
                np.testing.assert_allclose(result, expected)

    def test_prefetch_covers_latency_and_braking_at_actual_speed(self):
        from scripts.task.aruco_board_visit.motion import prefetch_distance
        self.assertGreater(prefetch_distance(.15, .12, .35), .05)
        self.assertGreater(prefetch_distance(.15, .12, .35), prefetch_distance(.06, .12, .35))

    def test_wait_keeps_pending_check_and_running_zero_until_hold_deadline(self):
        from std_msgs.msg import Header
        node = SimpleNamespace(settings={'vision_hold_s': .8}, account_activity=Mock(),
                               controller=Mock(), guard_status={'state': 'joint_done'}, hold_local=Mock(),
                               header=Header, jog=Mock(), local_ik=Future())
        VisitNode.wait_local(node, 'ik', 1., .02)
        node.hold_local.assert_not_called()
        self.assertFalse(node.local_ik.cancelled())
        node.guard_status['state'] = 'running'
        VisitNode.wait_local(node, 'vision', 2., .5)
        self.assertEqual(list(node.jog.publish.call_args.args[0].velocities), [0.]*6)
        VisitNode.wait_local(node, 'vision', 2.3, .8)
        node.hold_local.assert_called_once()

    def test_teach_mode_rejection_is_reported_without_replanning(self):
        future = Future()
        reason = '机械臂模式未就绪：ctrl_mode=2'
        future.set_result(SimpleNamespace(success=False, message=reason))
        segment = SimpleNamespace(request=SimpleNamespace(kind='visit', key=('visit', 400)))
        node = SimpleNamespace(admission=(future, segment, time.monotonic()), can_handoff=lambda:True,
                               guard_status={'state':'idle'}, order=Mock())
        with self.assertRaisesRegex(ValueError, 'ctrl_mode=2'):
            VisitNode.accept_execution(node)
        node.order.ready.pop.assert_not_called()

    def test_pre_dispatch_idle_cannot_cancel_new_plan(self):
        node = SimpleNamespace(active=True, plan_id='new', plan_epoch=7, last_state='idle',
                               guard_status={'epoch': 7}, stop_tracking=Mock(), event=Mock())
        def send(epoch, state):
            VisitNode.on_guard(node, SimpleNamespace(data=json.dumps(dict(epoch=epoch, state=state, reason=''))))
        send(7, 'idle')
        send(8, 'joint_pausing')
        send(7, 'idle')
        node.stop_tracking.assert_not_called()
        self.assertEqual(node.guard_status['state'], 'joint_pausing')
        send(9, 'idle')
        node.stop_tracking.assert_called_once()

    def test_enable_in_flight_then_stop_while_feedback_still_joint_done(self):
        pending, stop = Future(), Future()
        node = SimpleNamespace(phase="local_stop", local_ik=None, first_step=None, controller=Mock(), hold_requested=False, enable_generation=3,
                               guard_status=dict(state='joint_done', stop_generation=3), permit=Mock(),
                               command=(pending, time.monotonic()))
        node.permit.call_async.return_value = stop
        VisitNode.hold_local(node)
        node.permit.call_async.assert_not_called()
        pending.set_result(SimpleNamespace(success=True, retry=False))
        self.assertFalse(VisitNode.check_local_command(node))
        VisitNode.hold_local(node)
        self.assertFalse(node.permit.call_async.call_args.args[0].enable)
        stop.set_result(SimpleNamespace(success=True, retry=False))
        VisitNode.check_local_command(node)
        VisitNode.hold_local(node)
        self.assertEqual(node.enable_generation, 3)
        node.guard_status.update(state='holding', stop_generation=4)
        VisitNode.hold_local(node)
        self.assertIsNone(node.enable_generation)
        node.permit.call_async.assert_called_once()

    def test_cancel_reanchored_work_leaves_foreground_intact(self):
        background, foreground = Future(), Future()
        planner = SimpleNamespace(jobs=dict(background=SimpleNamespace(future=background),
                                            foreground=SimpleNamespace(future=foreground)))
        Planner.cancel(planner, 'background')
        self.assertTrue(background.cancelled())
        self.assertFalse(foreground.cancelled())
        self.assertEqual(list(planner.jobs), ['foreground'])

    def test_expired_rgb_does_not_consume_new_rgb_wait_budget(self):
        def image(ns):
            header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns), frame_id='color')
            return SimpleNamespace(header=header, width=640, height=480)
        old, fresh = image(0), image(40_000_000)
        cam = GlobalCamera.__new__(GlobalCamera)
        cam.pending_images, cam.depth, cam.color_info = deque(), None, old
        cam.config = dict(rgbd_slop_s=.05, vision_timeout_s=.25)
        cam.options = dict(aligned_depth_topic='depth', frame_id='color')
        cam.node = Mock()
        cam.node.get_clock().now.return_value.nanoseconds = 1_060_000_000
        with patch('scripts.task.aruco_board_visit.camera.time.monotonic', return_value=10.) as clock, \
                patch('scripts.task.aruco_board_visit.camera.camera_model'), patch.object(LatestDetection, 'poll'):
            GlobalCamera.on_image(cam, old)
            clock.return_value += .04
            GlobalCamera.on_image(cam, fresh)
            clock.return_value += .02
            GlobalCamera.poll(cam)
            self.assertIs(cam.latest[0], old)
            self.assertEqual(len(cam.pending_images), 1)
            cam.depth = image(40_000_000)
            GlobalCamera.poll(cam)
            self.assertIs(cam.latest[0], fresh)
            self.assertIs(cam.latest[-1], cam.depth)


def test_static_goal_does_not_move_on_timer_ticks_and_resets_after_camera_gap():
    from scripts.task.aruco_board_visit.motion import StaticBoardReference
    import numpy as np
    ref = StaticBoardReference()
    cfg = dict(vision_timeout_s=.33, local_position_deadband_m=.0015, local_angle_deadband_deg=.7)
    goal = np.array([0., 0., .1, 0., 0., 0., 1.])
    ref.update(goal, 1., cfg)
    moved = goal.copy()
    moved[0] += .004
    assert np.allclose(ref.update(moved, 1.03, cfg), goal)
    assert np.allclose(ref.update(moved, 1.03, cfg), goal)
    assert np.allclose(ref.update(moved, 1.8, cfg), moved)


def test_lock_wait_recovers_expires_and_restarts_alignment_on_motion():
    from scripts.task.aruco_board_visit.motion import MovedLock, MissingLock
    import pytest
    node = SimpleNamespace(verify_lock=Mock(), event=Mock(), stage=Mock(), reset_local=Mock(),
                           order=SimpleNamespace(current=200), settings={'reacquire_timeout_s': 3.},
                           lock_wait_since=None, clock=lambda: 1., pending_dispatch='old')
    node.verify_lock.side_effect = MissingLock()
    assert not VisitNode.lock_ready(node, 10.)
    assert not VisitNode.lock_ready(node, 11.)
    node.verify_lock.side_effect = None
    assert VisitNode.lock_ready(node, 12.)
    node.verify_lock.side_effect = MissingLock()
    assert not VisitNode.lock_ready(node, 20.)
    with pytest.raises(ValueError, match='超时'):
        VisitNode.lock_ready(node, 23.)
    node.verify_lock.side_effect = MovedLock()
    assert not VisitNode.lock_ready(node, 24.)
    assert node.pending_dispatch is None
    node.reset_local.assert_called_once()
    assert node.stage.call_args.args[0] == 'local'


def test_async_path_carry_stays_on_old_waypoint_and_stops_near_handoff():
    q = np.zeros(6)
    actual = np.r_[np.zeros(6), 1.]
    approved = actual.copy()
    approved[0] = .04
    endpoint = actual.copy()
    endpoint[0] = .10
    node = SimpleNamespace(controller=SimpleNamespace(last_command_twist=None, measured_velocity=None),
                           config={'control': {'linear_acceleration': .4}, 'ik_timeout': .1, 'command_timeout': .1},
                           planner=Mock(), order=SimpleNamespace(current=100), event=Mock(), local_ik=None,
                           approved=approved, path_joints=np.array([q]), path_scene=1,
                           scene=SimpleNamespace(revision=1), approved_goal=endpoint, carry_since=None,
                           usable_path=Mock(return_value=(False, False)))
    node.planner.check_local_path.return_value = Future()
    target = endpoint.copy()
    target[1] = .006
    VisitNode.approve_pose(node, q, target, 1., actual)
    assert node.approved is approved
    assert node.local_ik is not None
    node.event.assert_called_once()
    close = actual.copy()
    close[0] = .09
    VisitNode.approve_pose(node, q, target, 1.01, close)
    assert node.approved is None


def test_static_rotation_update_preserves_subthreshold_position():
    from scipy.spatial.transform import Rotation
    from scripts.task.aruco_board_visit.motion import StaticBoardReference
    cfg = dict(vision_timeout_s=.33, local_position_deadband_m=.0015, local_angle_deadband_deg=.7)
    reference = StaticBoardReference()
    goal = np.r_[np.zeros(6), 1.]
    reference.update(goal, 1., cfg)
    moved = np.r_[.001, 0., 0., Rotation.from_euler('x', 8, degrees=True).as_quat()]
    result = reference.update(moved, 1.15, cfg)
    np.testing.assert_array_equal(result[:3], goal[:3])
    assert abs(result[3]) > .01
