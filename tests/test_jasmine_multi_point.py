"""Isolated unit checks. Use the project ROS and RealSense message environment."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np

try:
    from scripts.task.jasmine_multi_point.perception.capture import Bud, fuse_surfaces as fuse
    from scripts.task.jasmine_multi_point.visit import waypoint, errors, check
    from scripts.task.jasmine_multi_point.motion import config, joint, MoveItClient
    from scripts.task.jasmine_multi_point.perception.surface import Surface
    from scripts.task.visual_servo.geometry import matrix, tcp_transform
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy', 'realsense2_camera_msgs', 'sensor_msgs', 'action_msgs'):
        raise
    raise unittest.SkipTest('Use ROS wrapper with RealSense messages') from exc


def sample(x=0.0, serial=1, depth=0.164):
    v = Surface(serial, np.array([x, 0.0, depth]), int(round(320 + x * 1000)))
    return Bud(v, np.array([320 + x * 1000, 240]), (1, 2, 3))


class MultiVisitTests(unittest.TestCase):
    def test_reordered_ids_and_duplicate_exposures(self):
        frames = [[sample(0.02, i), sample(-0.02, i)] for i in range(3)]
        frames[1].reverse()
        items = fuse(frames)
        self.assertEqual([b.view.track for b in items], [300, 340])
        self.assertEqual(items[0].exposures, (0, 1, 2))
        self.assertEqual(fuse([[sample()]] * 3), [])
        self.assertEqual(fuse([[], [sample()]]), [])

    def test_unbounded_queue_including_off_axis(self):
        from scripts.task.jasmine_multi_point.visit import select_targets

        views = [sample(0.06)] + [sample(x) for x in np.linspace(-0.036, 0.036, 6)]
        queue, skipped = select_targets(views, np.eye(4), np.eye(4))
        self.assertEqual([p['name'] for _, p in queue], [f'P{i}' for i in range(1, 8)])
        self.assertFalse(skipped)
        self.assertEqual(select_targets([], np.eye(4), np.eye(4))[0], [])

    def test_instability_and_loss(self):
        from collections import Counter

        rejected = Counter()
        self.assertEqual(
            fuse([[sample(serial=i, depth=z)] for i, z in enumerate([0.25, 0.25, 0.254])], rejected), []
        )
        self.assertEqual(rejected, {'unstable_position': 1})
        self.assertEqual(fuse([[sample(serial=i)] for i in range(2)], rejected), [])
        self.assertEqual(rejected['insufficient_frames'], 1)

    def test_fixed_tool_offset_and_round_trip(self):
        tool = tcp_transform([0, -0.06, 0.082, 0, 0, 0])
        v = sample(0.02).view
        p = waypoint('P1', v, np.eye(4), np.linalg.inv(tool))
        data = config([p, joint('O1', [0] * 6)])
        self.assertEqual([pt['hold_seconds'] for pt in data['points']], [2.0, 0.25])
        actual = matrix(p['position_m'] + p['orientation_xyzw']) @ tool
        np.testing.assert_allclose(actual[:3, 3], [0.02, 0, 0.154], atol=1e-10)
        check(errors(v, actual))

    def test_no_initial_region_but_still_checks_arrival(self):
        for z in (0.11, 0.26):
            p = waypoint('P1', sample(0.08, depth=z).view, np.eye(4), np.eye(4))
            np.testing.assert_allclose(p['position_m'], [0.08, 0, z - 0.01])
        with self.assertRaises(ValueError):
            waypoint('P1', sample(depth=float('nan')).view, np.eye(4), np.eye(4))
        for lateral, gap in [(4, 10), (0, 6), (0, 14), (0, 150), (0, float('nan'))]:
            with self.assertRaises(ValueError):
                check(dict(lateral_mm=lateral, gap_mm=gap, tip_gap_mm=7))

    def batch_fixture(self, *, decline=False, skip=(), after_confirm=None):
        from unittest.mock import patch
        from moveit_msgs.msg import PlanningScene, DisplayTrajectory
        from scripts.task.common.planning_scene import fingerprint
        from scripts.task.jasmine_multi_point.visit import run_locked, select_targets
        from scripts.task.jasmine_multi_point.motion import UnplannedPair

        q = (0.1,) * 6
        c = Mock(settings={'start_tolerance_rad': 0.003})
        c.scene_fingerprint = fingerprint
        c.current.return_value.q = q
        scene = PlanningScene()
        c.scene.apply.return_value = c.scene.get.return_value = scene
        c.preview_message = DisplayTrajectory()
        observed = [sample(-0.01), sample(0.01)]
        queue, _ = select_targets(observed, np.eye(4), np.eye(4))
        actions, cache = [], {}
        pose = np.eye(4)
        source = Mock()

        def plan(client, log, scene_cfg, goal, back, outbound):
            outbound()
            actions.append(('plan', goal['name']))
            self.assertEqual(back['joints_rad'], list(q))
            self.assertEqual(goal['hold_seconds'], 2.0)
            if goal['name'] in skip:
                raise UnplannedPair('planning failed')
            cache[goal['name']] = dict(
                initial=q,
                points=[goal, back],
                segments=[
                    dict(scene=fingerprint(scene), endpoint=q, trajectory=p['name']) for p in (goal, back)
                ],
            )
            return cache[goal['name']]

        def confirm(names):
            actions.append(('confirm', names))
            if decline:
                raise InterruptedError('declined')
            if after_confirm:
                after_confirm(c)

        def execute(client, log, scene_cfg, reviewed, outbound, returning):
            outbound()
            goal, back = reviewed['points']
            self.assertIs(reviewed, cache[goal['name']])
            actions.append(('execute', goal['name'], back['name']))
            pose[:3, 3] = goal['position_m']
            returning()

        def run():
            with patch('scripts.task.jasmine_multi_point.visit.capture', side_effect=AssertionError), patch(
                'scripts.task.jasmine_multi_point.visit.plan_pair', side_effect=plan
            ), patch('scripts.task.jasmine_multi_point.visit.execute_pair', side_effect=execute):
                run_locked(
                    c,
                    Mock(),
                    {},
                    queue,
                    q,
                    lambda _: pose.copy(),
                    source,
                    False,
                    observed=observed,
                    confirm_batch=confirm,
                )

        return run, actions, c, source

    def test_static_locked_visits_do_not_reacquire_or_chain_goals(self):
        run, actions, c, source = self.batch_fixture()
        run()
        self.assertEqual(
            actions,
            [
                ('plan', 'P1'),
                ('plan', 'P2'),
                ('confirm', ('P1', 'P2')),
                ('execute', 'P1', 'O1'),
                ('execute', 'P2', 'O2'),
            ],
        )
        self.assertEqual(c.publish_plan.call_args.args[1], ['P1', 'O1', 'P2', 'O2'])
        self.assertEqual(c.stable.call_count, 2)
        source.frame.assert_not_called()

    def test_skips_are_not_authorized(self):
        run, actions, c, _ = self.batch_fixture(skip=('P1',))
        run()
        self.assertEqual(actions[-2:], [('confirm', ('P2',)), ('execute', 'P2', 'O2')])
        self.assertEqual(c.publish_plan.call_args.args[1], ['P2', 'O2'])
        run, actions, c, _ = self.batch_fixture(skip=('P1', 'P2'))
        with self.assertRaisesRegex(RuntimeError, '没有可往返'):
            run()
        self.assertEqual(actions, [('plan', 'P1'), ('plan', 'P2')])
        c.publish_plan.assert_not_called()

    def test_changed_origin_at_approval_aborts_batch(self):
        run, actions, c, _ = self.batch_fixture(
            after_confirm=lambda c: setattr(c.current.return_value, 'q', (0.0,) * 6)
        )
        with self.assertRaisesRegex(RuntimeError, '观察位'):
            run()
        self.assertEqual(actions[-1][0], 'confirm')
        c.stable.assert_not_called()

    def test_live_batch_requests_one_key_and_checks_display(self):
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point.live import approve_batch

        c = Mock(allow_execution=True, task_gate_closed=True, batch_authorized=False)
        with patch('scripts.task.jasmine_multi_point.live.confirm_key') as key:
            approve_batch(c, ('P1', 'P3'), 'test')
            key.assert_called_once()
            self.assertIn('P1, P3', key.call_args.args[0])
            self.assertEqual(c.check_output.call_count, 2)
            c.display.get_subscription_count.return_value = 0
            with self.assertRaisesRegex(RuntimeError, 'RViz'):
                approve_batch(c, ('P1',), 'test')
            key.assert_called_once()

    def test_surface_envelope_follows_tool_not_flower_axis(self):
        from scipy.spatial.transform import Rotation
        from scripts.task.jasmine_multi_point.targets import envelope

        v = sample(0.06, depth=0.267).view
        origin = np.eye(4)
        origin[:3, :3] = Rotation.from_euler('y', 0.7).as_matrix()
        obj = envelope(1, v, origin)
        self.assertEqual(obj['shape'], 'cylinder')
        z = Rotation.from_quat(obj['orientation_xyzw']).as_matrix()[:, 2]
        np.testing.assert_allclose(z, origin[:3, 2], atol=1e-9)
        height, radius = obj['dimensions_m']
        self.assertAlmostEqual(radius, 0.024)
        front = obj['position_m'] - z * height / 2
        goal = waypoint('P1', v, origin, np.eye(4))
        np.testing.assert_allclose(front - goal['position_m'], 0.004 * z, atol=1e-10)
        with self.assertRaises(ValueError):
            check(dict(lateral_mm=0, gap_mm=9, envelope_gap_mm=3))

    def test_single_exposure_cannot_authorize_execution(self):
        from scripts.task.jasmine_multi_point.visit import run_locked

        b = sample()
        b.exposures = (1, 1, 2)
        c = Mock()
        with self.assertRaisesRegex(RuntimeError, '多帧'):
            run_locked(
                c, Mock(), {}, [(b, {})], (), Mock(), Mock(), False, observed=[b], confirm_batch=Mock()
            )
        c.tick.assert_not_called()

    def test_preview_pause_does_not_change_executed_trajectory(self):
        from scripts.task.jasmine_multi_point.motion import VisitClient
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        client = object.__new__(VisitClient)
        client.display = Mock()
        path = RobotTrajectory()
        path.joint_trajectory.points.append(JointTrajectoryPoint())
        client.publish_plan([0.0] * 6, [path, path])
        shown = client.preview_message.trajectory
        self.assertEqual(shown[0].joint_trajectory.points[-1].time_from_start.sec, 2)
        self.assertEqual(len(shown[1].joint_trajectory.points), 1)
        self.assertEqual(len(path.joint_trajectory.points), 1)

    def test_cancel_batch_prevents_departure(self):
        run, actions, c, _ = self.batch_fixture(decline=True)
        with self.assertRaises(InterruptedError):
            run()
        self.assertEqual(actions, [('plan', 'P1'), ('plan', 'P2'), ('confirm', ('P1', 'P2'))])
        c.stable.assert_not_called()

    def test_unplannable_pair_never_leaves_origin(self):
        from unittest.mock import patch
        from pathlib import Path
        from moveit_msgs.msg import MoveItErrorCodes
        from scripts.task.common.moveit_client import PlanningError
        from scripts.task.jasmine_multi_point.motion import plan_pair, UnplannedPair

        c = Mock()
        failure = RuntimeError('planning only')
        failure.__cause__ = PlanningError(MoveItErrorCodes(val=MoveItErrorCodes.FAILURE))
        with patch('scripts.task.jasmine_multi_point.motion.RunLog'), patch(
            'scripts.task.jasmine_multi_point.motion.MultiPointTask'
        ) as tasks:
            tasks.return_value.run.side_effect = failure
            with self.assertRaises(UnplannedPair):
                plan_pair(
                    c,
                    Mock(directory=Path('/unused')),
                    {},
                    waypoint('P1', sample().view, np.eye(4), np.eye(4)),
                    joint('O1', [0.0] * 6),
                    Mock(),
                )
        c.check_state.assert_called_once()
        c.execute.assert_not_called()

    def test_rejected_refresh_never_submits(self):
        client = SimpleNamespace(
            tick=Mock(),
            external_status=[],
            execution=Mock(),
            stable=lambda **kwargs: SimpleNamespace(q=[0] * 6),
            settings={'start_tolerance_rad': 0.003},
            before_send=Mock(side_effect=ValueError('stale')),
        )
        with self.assertRaisesRegex(ValueError, 'stale'):
            MoveItClient.execute(client, None, [0] * 6, 1.0)
        client.execution.send_goal_async.assert_not_called()
        self.assertIsNone(client.before_send)

    def test_live_window_uses_bracket_not_latest(self):
        from scripts.task.jasmine_multi_point.live import Live
        from scripts.task.jasmine_multi_point.camera.rgbd import Stamp
        from unittest.mock import patch

        t = 100.0
        live = Live.__new__(Live)
        live.c = Mock()
        live.after = t - 0.1
        live.fatal = live.previous = None
        live.session = 'round'
        live.cfg = dict(max_feedback_gap_s=0.05, max_age_s=0.23, rgbd_slop_s=0.012)
        live.source = SimpleNamespace(
            optics=SimpleNamespace(serial='d405', frame='rgb', depth_frame='depth', digest='sha')
        )
        live.monitor = Mock()
        live.log = Mock()
        live.packet = (None, None, [Stamp('round', 'd405', k, 1, t, 'sha') for k in ['rgb', 'depth']])
        live.history = [
            SimpleNamespace(stamp=t + dt, q=[x] + [0] * 5)
            for dt, x in [(-0.01, 0.0), (0.01, 0.002), (0.03, 0.0025)]
        ]
        live.start = live.history[0]
        live.work = tcp_transform
        with patch('scripts.task.jasmine_multi_point.live.time.time', return_value=t + 0.03), patch(
            'scripts.task.jasmine_multi_point.live.bgr'
        ), patch('scripts.task.jasmine_multi_point.live.depth_image'):
            result = live.frame()
            self.assertAlmostEqual(result[3][0, 3], 0.001)
            self.assertEqual(live.previous[0].serial, 1)

    def test_closed_driver_and_nonzero_origin_before_launch(self):
        from scripts.task.jasmine_multi_point import startup
        from scripts.piperl.launch_official import launch_arguments
        from scripts.piperl.deployment import load_driver_config
        from unittest.mock import patch

        args = launch_arguments('driver', load_driver_config(), startup.driver_command()[2:])
        self.assertIn('control_enabled:=false', args)
        self.assertIn('auto_enable:=false', args)
        self.assertNotIn('control_enabled:=true', args)
        rt = Mock()
        q = (0.1, 1.2, -1.3, 0.01, 0.6, -0.2)
        c = rt.client
        c.stable.return_value = SimpleNamespace(q=q, stamp=1.0)
        c.node.count_publishers.return_value = 0
        c.gate.service_is_ready.return_value = False
        rt.names.return_value = set()
        from pathlib import Path

        log = Mock(directory=Path('/unused'))

        def launch(kind, cmd):
            if kind == 'planning':
                self.assertEqual(c.observation, q)
                self.assertTrue(c.task_gate_closed)
                log.write.assert_called_once()
                self.assertEqual(tuple(log.write.call_args.args[1]['initial_positions'].values()), q)
                self.assertIn('JASMINE_PLANNING_MODE=preview', cmd)

        rt.spawn.side_effect = launch
        with patch.object(startup, 'wait_ready'), patch.object(startup.time, 'sleep'), patch(
            'scripts.task.jasmine_multi_point.frames.attach'
        ) as attach:
            startup.start(rt, log, False, camera_settings={})
            attach.assert_called_once_with(c, {}, log)
            rt.names.return_value = {'move_group'}
            with self.assertRaisesRegex(RuntimeError, '禁止接管'):
                startup.start(rt, log, False, camera_settings={})
            attach.assert_called_once()
        self.assertEqual(c.call.call_count, 1)
        self.assertFalse(c.call.call_args.args[1].data)

    def test_wait_keeps_origin_and_retries_only_visual_misses(self):
        from scripts.task.jasmine_multi_point.visit import wait_for_targets
        from scripts.task.jasmine_multi_point.perception.capture import Unconfirmed
        from unittest.mock import patch

        c = Mock(settings={'start_tolerance_rad': 0.003})
        q = (0.1, 1.0, -1.0, 0.1, 0.4, 0.2)
        c.current.return_value.q = q
        args = (c, Mock(), Mock(), q, np.eye(4), np.eye(4))
        with patch(
            'scripts.task.jasmine_multi_point.visit.capture',
            side_effect=[[], Unconfirmed('ambiguous'), [sample(0.055)]],
        ) as read:
            self.assertEqual(len(wait_for_targets(*args)[1]), 1)
            self.assertEqual(read.call_count, 3)
        c.execute.assert_not_called()
        with patch('scripts.task.jasmine_multi_point.visit.capture', side_effect=ValueError('clock')):
            with self.assertRaisesRegex(ValueError, 'clock'):
                wait_for_targets(*args)
        c.current.return_value.q = (0.0,) * 6
        with self.assertRaises(RuntimeError):
            wait_for_targets(*args)

    def test_disagreeing_controller_cannot_open_gate(self):
        from scripts.task.jasmine_multi_point.live import PhysicalClient
        from unittest.mock import patch

        c = object.__new__(PhysicalClient)
        c.settings = {'start_tolerance_rad': 0.003}
        c.external_status = []
        c.allow_execution = c.task_gate_closed = True
        c.batch_authorized = False
        c.before_send = Mock()
        with self.assertRaisesRegex(RuntimeError, "授权"):
            c.execute(None, [0.1] * 6, 1.0)
        c.batch_authorized = True
        c.before_send = Mock()
        c.tick = Mock()
        c.stable = Mock(return_value=SimpleNamespace(q=[0.1] * 6))
        c.current = Mock(return_value=c.stable.return_value)
        c.execution = Mock()
        c.command_feedback = Mock()
        c.command_feedback.get.return_value.q = [0.0] * 6
        c.node = Mock()
        c.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_name='joint_state_broadcaster', endpoint_gid=[1])
        ]
        with patch('scripts.task.jasmine_multi_point.live.set_forwarding') as gate:
            with self.assertRaises(RuntimeError):
                c.execute(None, [0.1] * 6, 1.0)
            gate.assert_called_once_with(c, False)
            c.execution.send_goal_async.assert_not_called()
        c.allow_execution = False
        with self.assertRaises(RuntimeError):
            c.execute(None, [0.1] * 6, 1.0)

    def test_live_search_drops_one_invalid_pair_without_reusing_it(self):
        from scripts.task.jasmine_multi_point.live import Live
        from scripts.task.jasmine_multi_point.camera.rgbd import Stamp
        from unittest.mock import patch

        live = Live.__new__(Live)
        live.c = Mock(task_gate_closed=True, hold_origin=True)
        live.c.tick.side_effect = lambda health: live.monitor()
        live.identity = b'owner'
        live.owner = lambda: live.identity
        live.session = 'trial'
        live.cfg = dict(max_feedback_gap_s=0.05, max_age_s=0.23, rgbd_slop_s=0.012)
        live.expected = {'serial': 'device'}
        live.source = SimpleNamespace(
            blocked=False,
            reason='unmatched_image_info_metadata',
            snapshot=live.expected,
            optics=SimpleNamespace(serial='device', frame='rgb', depth_frame='depth', digest='sha'),
        )
        live.log = Mock()
        live.fatal = None
        live.reject_count = 0
        live.last_rejection = ''
        live.searching = True
        live.after = 100.0
        live.start = SimpleNamespace(q=[0.0] * 6)
        live.history = [SimpleNamespace(stamp=100.0 + dt, q=[0.0] * 6) for dt in [0.02, 0.04]]
        live.work = tcp_transform

        def pair(i, t):
            return [Stamp('trial', 'device', k, i, t, 'sha') for k in ['rgb', 'depth']]

        live.previous = pair(48, 100.0)
        live.arrived('old', 'old', live.previous, None)
        live.failure('unmatched_image_info_metadata')
        self.assertIsNone(live.packet)
        self.assertFalse(live.finish_search())
        live.log.event.assert_called_once()
        with patch('scripts.task.jasmine_multi_point.live.time.time', return_value=100.05), patch(
            'scripts.task.jasmine_multi_point.live.time.sleep',
            side_effect=lambda _: live.arrived('new', 'depth', pair(50, 100.03), None),
        ), patch('scripts.task.jasmine_multi_point.live.bgr', side_effect=lambda x: x), patch(
            'scripts.task.jasmine_multi_point.live.depth_image'
        ):
            self.assertEqual(live.frame()[0], 'new')
            self.assertEqual(live.previous[0].serial, 50)
            self.assertTrue(live.finish_search())
            live.failure('unmatched_image_info_metadata')
            with self.assertRaisesRegex(RuntimeError, 'unmatched_image_info_metadata'):
                live.monitor()
        live.searching = True
        live.c.task_gate_closed = False
        with self.assertRaises(RuntimeError):
            live.monitor()
        live.c.task_gate_closed = True
        live.source.snapshot = {'serial': 'wrong'}
        with self.assertRaisesRegex(RuntimeError, '标定'):
            live.monitor()
        live.failure('changed', fatal=True)
        with self.assertRaisesRegex(RuntimeError, 'changed'):
            live.monitor()


class LockedCameraTests(unittest.TestCase):
    """Exercise the physical tick path with synthetic feedback, never a ROS driver."""

    def setUp(self):
        import threading
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point.live import Live, PhysicalClient

        c = self.c = PhysicalClient.__new__(PhysicalClient)
        c.settings = dict(feedback_timeout=0.25, diagnostic_timeout=1.0)
        c.feedback = Mock()
        c.cancel_requested = threading.Event()
        c.baseline = 0.0
        c.feedback_gid = b'driver'
        c.feedback_identity = Mock(return_value=c.feedback_gid)
        c.check_origin = Mock()
        c.driver_owned = c.hold_origin = c.task_gate_closed = c.allow_execution = True
        c.batch_authorized = False
        c.node = Mock()
        c.node.count_publishers.return_value = 0
        live = self.live = Live.__new__(Live)
        live.c = c
        c.monitor = live.monitor
        live.searching = False
        live.age_warning_since = None
        live.identity = c.feedback_gid
        live.owner = c.feedback_identity
        live.cfg = dict(max_age_s=0.23)
        live.fatal = None
        live.last_rejection = ''
        live.reject_count = 0
        live.expected = dict(serial='d405')
        live.source = SimpleNamespace(blocked=False, snapshot=live.expected, reason='')
        live.log = Mock()
        self.send(1, 0.2736)
        for key, value in [('startup_offset', 0.0), ('time.time', 100.0), ('time.sleep', None)]:
            patcher = patch('scripts.task.jasmine_multi_point.live.' + key, return_value=value)
            self.addCleanup(patcher.stop)
            mock = patcher.start()
            if key == 'time.sleep':
                self.sleep = mock

    def send(self, serial, age):
        pair = [SimpleNamespace(serial=serial, exposure_s=100.0 - age) for _ in range(2)]
        self.live.arrived(None, None, pair, None)

    def test_locked_at_origin_warns_once_per_stale_interval_without_waiting(self):
        for execute in (True, False):
            self.c.allow_execution = execute
            self.send(1, 0.2736)
            self.c.tick(True)
            self.send(2, 0.26)
            self.c.tick(True)
            self.send(3, 0.035)
            self.c.tick(True)
            self.assertEqual(self.live.packet[2][0].serial, 3)
            self.assertFalse(self.live.searching)
            self.assertTrue(self.c.task_gate_closed)
            self.assertFalse(self.c.batch_authorized)
        self.assertEqual(self.c.check_origin.call_count, 6)
        self.assertEqual(self.c.feedback.health.call_count, 6)
        self.sleep.assert_not_called()
        self.assertEqual(
            [call.args[0] for call in self.live.log.event.call_args_list],
            ['rgbd_age_warning', 'rgbd_age_recovered'] * 2,
        )

    def test_skew_wait_timeout_and_no_motion(self):
        from unittest.mock import patch

        self.live.failure('rgbd_skew')
        with patch('scripts.task.jasmine_multi_point.live.time.monotonic', side_effect=[1.0, 1.5, 2.0]):
            with self.assertRaisesRegex(RuntimeError, '等待新鲜彩深帧超时'):
                self.c.tick(True)
        self.assertTrue(self.c.task_gate_closed)
        self.assertFalse(self.c.batch_authorized)

    def test_recoverable_skew_but_not_clock_or_identity_errors(self):
        self.live.failure('rgbd_exposure_skew')
        self.sleep.side_effect = lambda _: self.send(2, 0.03)
        self.c.tick(True)
        self.sleep.assert_called_once()
        self.live.failure('hardware_header_discontinuity')
        with self.assertRaisesRegex(RuntimeError, 'hardware_header_discontinuity'):
            self.c.tick(True)
        self.send(3, -0.001)
        with self.assertRaisesRegex(RuntimeError, '超前'):
            self.c.tick(True)
        self.send(4, 0.30)
        self.live.failure('camera_publisher_changed', fatal=True)
        with self.assertRaisesRegex(RuntimeError, 'camera_publisher_changed'):
            self.c.tick(True)
        self.sleep.assert_called_once()

    def test_p4_stale_during_arrival_and_return(self):
        self.c.batch_authorized = True
        self.c.task_gate_closed = self.c.hold_origin = False
        self.send(4, 0.2434)
        self.c.tick(True)
        self.live.log.event.assert_called_once_with(
            'rgbd_age_warning',
            reason='stale_exposure',
            serial=4,
            age_ms=243.4,
            limit_ms=230.0,
            batch_authorized=True,
        )
        self.send(5, 2.5)
        self.c.tick(True)
        self.assertEqual(self.live.log.event.call_count, 1)
        self.c.task_gate_closed = True
        self.c.tick(True)
        self.send(6, 0.035)
        self.c.tick(True)
        self.assertEqual(self.live.log.event.call_args.args[0], 'rgbd_age_recovered')
        self.assertEqual(self.c.feedback.health.call_count, 4)
        self.sleep.assert_not_called()

    def test_rejected_old_headers_kernel_and_exposures_are_advisory_only_after_lock(self):
        self.c.batch_authorized = True
        for reason in ('unmatched_stale_header', 'stale_kernel_timestamp', 'stale_capture'):
            self.live.failure(reason)
            self.c.tick(True)
            self.assertIsNone(self.live.packet)
            self.assertEqual(self.live.log.event.call_args.args[0], 'rgbd_age_warning')
            self.assertEqual(self.live.log.event.call_args.kwargs['reason'], reason)
            self.send(7, 0.01)
            self.c.tick(True)
        self.sleep.assert_not_called()

    def test_prelock_expired_packet_cannot_lock(self):
        self.live.searching = True
        self.assertFalse(self.live.finish_search())
        self.live.failure('stale_capture')
        self.assertFalse(self.live.finish_search())
        self.assertTrue(self.live.searching)
        self.send(2, 0.03)
        self.assertTrue(self.live.finish_search())
        self.assertFalse(self.live.searching)
        self.send(3, 0.2434)
        self.c.tick(True)
        self.assertEqual(self.live.log.event.call_args.args[0], 'rgbd_age_warning')

    def test_recheck_both_exposures_when_locking(self):
        self.live.searching = True
        # Simulate a callback publishing another pair just as monitor() returns.
        self.live.monitor = Mock(side_effect=lambda: self.send(2, 0.2434))
        self.assertFalse(self.live.finish_search())
        self.live.monitor.side_effect = None
        self.live.packet[2][1].exposure_s = 100.001
        with self.assertRaisesRegex(RuntimeError, '超前'):
            self.live.finish_search()
        self.assertTrue(self.live.searching)

    def test_warning_does_not_mask_faults_after_authorization(self):
        self.c.batch_authorized = True
        self.c.tick(True)
        for reason in (
            'invalid_kernel_age',
            'invalid_capture_timestamp',
            'rgbd_exposure_skew',
            'hardware_header_discontinuity',
            'no_packet',
        ):
            self.live.failure(reason)
            with self.assertRaisesRegex(RuntimeError, reason):
                self.c.tick(True)
        self.send(2, -0.002)
        with self.assertRaisesRegex(RuntimeError, '超前'):
            self.c.tick(True)
        self.send(3, float('nan'))
        with self.assertRaisesRegex(RuntimeError, '无效'):
            self.c.tick(True)
        self.live.failure('stale_capture', fatal=True)
        with self.assertRaisesRegex(RuntimeError, 'stale_capture'):
            self.c.tick(True)
        self.sleep.assert_not_called()

    def test_robot_faults_and_cancellation_interrupt_recovery(self):
        self.live.failure('rgbd_skew')
        self.c.check_origin.side_effect = [None, RuntimeError('起点偏离')]
        with self.assertRaisesRegex(RuntimeError, '起点偏离'):
            self.c.tick(True)
        self.c.check_origin.side_effect = None
        self.sleep.side_effect = lambda _: self.c.cancel_requested.set()
        with self.assertRaises(InterruptedError):
            self.c.tick(True)

    def test_cancel_and_feedback_checked_even_when_old(self):
        self.c.batch_authorized = True
        self.c.tick(True)
        self.c.feedback.health.side_effect = RuntimeError('反馈超时')
        with self.assertRaisesRegex(RuntimeError, '反馈超时'):
            self.c.tick(True)
        self.c.feedback.health.side_effect = None
        self.c.cancel_requested.set()
        with self.assertRaises(InterruptedError):
            self.c.tick(True)


class DisplayTests(unittest.TestCase):
    def test_memory_display_keeps_original_unchanged(self):
        import cv2
        import socket
        import uuid
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point.viewer import publish, address

        session = uuid.uuid4().hex
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        response = dict(detections=[dict(box_xyxy=[20, 30, 70, 80], confidence=0.8, class_id=0)])
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver, patch('cv2.imwrite') as save:
            receiver.settimeout(1)
            receiver.bind(address(session))
            publish(session, image, response, [], 'partial_contour', 'O', 1)
            data = receiver.recv(256000)
            result = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            self.assertGreater(result[30, 40, 2], 100)
            self.assertFalse(image.any())
            save.assert_not_called()
        publish(session, image, response, [(50, 50)], 'Fused targets', 'O', 2, True)

    def test_shared_memory_is_temporary(self):
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point.perception.capture import memory_worker

        with patch('scripts.task.jasmine_multi_point.perception.inference.worker_session') as worker:
            with memory_worker() as channel:
                self.assertEqual(str(channel.parent), '/dev/shm')
                self.assertTrue(channel.is_dir())
                worker.assert_called_once_with(channel)
            self.assertFalse(channel.exists())


class SurfaceTests(unittest.TestCase):
    def setUp(self):
        from scripts.task.common.aruco import Camera
        from scripts.task.jasmine_multi_point.perception.surface import locate

        k = np.array([[400.0, 0, 320], [0, 400, 240], [0, 0, 1]])
        cam = Camera(640, 480, k, np.zeros(5))
        self.opt = SimpleNamespace(
            color=cam,
            depth=cam,
            scale=0.001,
            color_T_depth=np.eye(4),
            work_T_color=np.eye(4),
            color_T_work=np.eye(4),
        )
        self.depth = np.full((480, 640), 350, dtype=np.uint16)
        self.depth[233:248, 313:328] = 150
        self.det = dict(box_xyxy=[310, 230, 330, 250], class_id=0, class_name='bud_mature', confidence=0.9)
        self.response = dict(detections=[self.det], tracks=[dict(self.det, track_id=12)])
        self.locate = locate

    def test_measured_surface_native_projection_and_base(self):
        from scripts.task.jasmine_multi_point.perception.surface import guide

        self.opt.color_T_depth[0, 3] = 0.0003
        self.opt.work_T_color[0, 3] = 0.012
        self.opt.color_T_work = np.linalg.inv(self.opt.work_T_color)
        pose = np.eye(4)
        pose[1, 3] = 0.1
        (row,) = self.locate(self.depth, self.opt, self.response, pose)
        self.assertEqual(row['reason'], '')
        self.assertEqual(row['track'], 12)
        self.assertAlmostEqual(row['camera_m'][2], 0.150)
        np.testing.assert_allclose(row['base_m'], np.array(row['camera_m']) + [0.012, 0.1, 0])
        np.testing.assert_allclose(row['pixel'], self.opt.color.project(np.array([row['camera_m']]))[0])
        np.testing.assert_array_equal(guide(self.opt), [288, 240])

    def test_oblique_patch_uses_supported_front_not_one_short_pixel(self):
        # The left part is a coherent 3 mm closer patch. Ignore a lone 5 mm spike.
        self.depth[233:248, 313:318] = 147
        self.depth[240, 320] = 145
        (row,) = self.locate(self.depth, self.opt, self.response)
        self.assertEqual(row['reason'], '')
        self.assertAlmostEqual(row['work_m'][2], 0.147)
        self.assertLess(row['pixel'][0], 318)

    def test_clipping_depth_ambiguity_and_tracker(self):
        from scripts.task.jasmine_multi_point.perception.capture import surface_buds

        def result():
            return self.locate(self.depth, self.opt, self.response)[0]

        self.response['tracks'] = []
        self.assertEqual(result()['reason'], 'no_track')
        self.assertEqual(surface_buds([result()], 1, 'work_m'), [])
        self.depth[:, 320:] = 250
        self.assertEqual(result()['reason'], 'mixed_depth')
        self.depth[:] = 0
        self.assertEqual(result()['reason'], 'invalid_depth')
        self.det['box_xyxy'] = [0, 230, 12, 250]
        self.assertEqual(result()['reason'], 'clipped')
        self.response['detections'].append(dict(self.det))
        self.assertEqual(result()['reason'], 'overlap')

    def test_six_frame_shared_surface_and_oversized_background(self):
        from scripts.task.jasmine_multi_point.perception.capture import surface_buds

        self.depth[:] = 280
        frames = [
            surface_buds(self.locate(self.depth, self.opt, self.response), i, 'work_m') for i in range(6)
        ]
        (bud,) = fuse(frames)
        target = waypoint('P1', bud.view, np.eye(4), np.eye(4))
        np.testing.assert_allclose(target['position_m'], [0.0, 0.0, 0.270], atol=0.0005)
        self.det['box_xyxy'] = self.response['tracks'][0]['box_xyxy'] = [295, 215, 345, 265]
        (row,) = self.locate(self.depth, self.opt, self.response)
        self.assertEqual(row['reason'], 'oversized_box')
        self.assertEqual(surface_buds([row], 7, 'work_m'), [])

    def test_close_surface_pair_does_not_hide_separate_bud(self):
        from scripts.task.jasmine_multi_point.perception.surface import Surface

        def frame(i):
            return [
                Bud(Surface(i, np.array([x, 0, 0.15]), tid), np.array([tid, 0]))
                for tid, x in enumerate([0, 0.011, 0.032])
            ]

        from collections import Counter

        rejected = Counter()
        result = fuse([frame(i) for i in range(6)], rejected)
        self.assertEqual([b.view.track for b in result], [0, 2])
        self.assertEqual(rejected, {'duplicate_position': 1})
        self.assertEqual(fuse([frame(1)] * 3), [])

    def test_capture_uses_distant_surface_when_white_contour_is_absent(self):
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point.perception.capture import capture
        from scripts.task.jasmine_multi_point.visit import select_targets

        source = SimpleNamespace(reset=Mock(), display_result=Mock(), optics=self.opt, channel=None)
        self.opt.work_T_color[0, 3] = 0.06
        self.opt.color_T_work = np.linalg.inv(self.opt.work_T_color)
        self.depth[:] = 260
        serials = iter(range(6))

        def frame():
            i = next(serials)
            return (
                np.zeros((480, 640, 3), np.uint8),
                self.depth,
                SimpleNamespace(serial=i, exposure_s=i / 30),
                np.eye(4),
            )

        source.frame = frame
        with patch('scripts.task.jasmine_multi_point.perception.capture.inference.Client') as client, patch(
            'scripts.task.jasmine_multi_point.perception.capture.check_worker'
        ):
            client.return_value.predict.return_value = self.response
            observed = capture(source, Mock(), 'O')
        self.assertEqual(len(observed), 1)
        queue, _ = select_targets(observed, np.eye(4), np.eye(4))
        self.assertEqual(len(queue), 1)
        np.testing.assert_allclose(queue[0][1]['position_m'], [0.06, 0, 0.25], atol=0.0005)
        self.assertEqual(queue[0][0].exposures, tuple(range(6)))

    def test_source_selects_qos_before_serial(self):
        from scripts.task.jasmine_multi_point.camera.source import Source, CHANNELS
        from rclpy.qos import ReliabilityPolicy

        policies = [ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT] * 3

        def endpoints(topic):
            idx = CHANNELS.index(topic.removeprefix('/handeye/cam/'))
            return [
                SimpleNamespace(
                    node_name='cam',
                    node_namespace='/handeye',
                    endpoint_gid=[idx],
                    qos_profile=SimpleNamespace(reliability=(policies + [None])[idx]),
                )
            ]

        node = Mock()
        node.get_publishers_info_by_topic.side_effect = endpoints
        node.create_client.return_value.service_is_ready.return_value = False
        source = Source(node, dict(limits=dict(camera_topic='/handeye/cam')), 'test', Mock(), Mock())
        source.sources()
        source.sources()
        self.assertEqual(source.reliable, [0, 2, 4])
        self.assertEqual(node.destroy_subscription.call_count, 3)


class DenseVisitTests(unittest.TestCase):
    def frames(self, distance=0.009):
        result = []
        for i in range(6):
            a, b = sample(0, i), sample(distance, i)
            a.box, b.box = (0, 0, 10, 10), (9, 0, 19, 10)
            a.confidence, b.confidence = 0.7, 0.9
            result.append([a, b])
        return result

    def test_covisible_close_neighbours(self):
        decisions = []
        self.assertEqual(len(fuse(self.frames(), decisions=decisions)), 2)
        self.assertEqual(decisions[0]['separate_frames'], 6)
        self.assertTrue(decisions[0]['distinct'])

    def test_duplicate_distance_overlap_and_fragmented_tracks(self):
        self.assertEqual([b.view.track for b in fuse(self.frames(0.003))], [323])
        frames = self.frames()
        for a, b in frames:
            a.box = b.box
        self.assertEqual([b.view.track for b in fuse(frames)], [329])
        frames = self.frames()
        self.assertEqual(
            len(fuse([row[:1] if i < 2 else row[1:] if i > 3 else row for i, row in enumerate(frames)])), 1
        )
        frames[-1].pop()
        self.assertEqual(len(fuse(frames)), 2)

    def test_tilted_waypoints_and_display(self):
        from scripts.task.jasmine_multi_point.approach import orientations
        from scripts.task.jasmine_multi_point.preview import markers

        tool = tcp_transform([0, -0.06, 0.082, 0.1, 0.1, 0.1])
        origin = tcp_transform([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        bud = sample()
        poses = list(orientations(origin))
        self.assertEqual(len(poses), 19)
        for pose, tilt, _, _ in poses:
            goal = waypoint('P1', bud.view, pose, np.linalg.inv(tool))
            work = matrix(goal['position_m'] + goal['orientation_xyzw']) @ tool
            np.testing.assert_allclose(work[:3, 3] + work[:3, 2] * 0.010, bud.view.surface, atol=1e-9)
            delta = errors(bud.view, work, origin)
            check(delta)
            self.assertAlmostEqual(delta['envelope_gap_mm'], 10 - 6 / np.cos(np.deg2rad(tilt)))
            msg = markers([bud], origin, ['P1'], [], {'P1': pose})
            tip = next(m for m in msg.markers if m.ns == 'jasmine/aim').points[1]
            np.testing.assert_allclose([tip.x, tip.y, tip.z], work[:3, 2] * 0.010, atol=1e-9)

    def test_only_recoverable_pair_failure_retries(self):
        from scripts.task.jasmine_multi_point.approach import choose_pair
        from scripts.task.jasmine_multi_point.motion import UnplannedPair

        search = Mock()
        search.records = {'P1': {'candidates': [{}, {}]}}
        search.ranked.return_value = [(0, 0, 'first', 'a'), (1, 1, 'second', 'b')]
        nominal = dict(name='P1')
        planner = Mock(side_effect=[UnplannedPair('return'), 'pair'])
        self.assertEqual(choose_pair(search, None, nominal, planner), 'pair')
        search.select.assert_called_once_with('P1', 1, 'b')
        self.assertEqual(search.records['P1']['candidates'][0]['failure'], 'return')
        planner = Mock(side_effect=RuntimeError('scene'))
        with self.assertRaisesRegex(RuntimeError, 'scene'):
            choose_pair(search, None, nominal, planner)
        planner.assert_called_once_with('first')
        search.ranked.return_value = []
        with self.assertRaises(UnplannedPair):
            choose_pair(search, None, nominal, planner)
        planner.assert_called_once_with('first')


class SoftBudTests(unittest.TestCase):
    def setUp(self):
        from moveit_msgs.msg import AllowedCollisionMatrix, AllowedCollisionEntry
        from scripts.task.jasmine_multi_point.contacts import CONNECTOR, PREFIX

        self.original = AllowedCollisionMatrix(
            entry_names=[CONNECTOR, 'camera', 'arm'],
            entry_values=[
                AllowedCollisionEntry(enabled=row)
                for row in [[False, True, False], [True, False, False], [False, False, False]]
            ],
        )
        self.scene = SimpleNamespace(
            allowed_collision_matrix=self.original,
            world=SimpleNamespace(collision_objects=[SimpleNamespace(id=PREFIX + '1')]),
        )
        self.c = Mock(task_gate_closed=True, hold_origin=True, batch_authorized=False)
        self.c.scene.get.return_value = self.c.scene.apply.return_value = self.scene

        def service(client, request, timeout):
            if client is self.c.scene.setter:
                self.scene.allowed_collision_matrix = request.scene.allowed_collision_matrix
                return SimpleNamespace(success=True)
            self.assertIs(client, self.c.scene.getter)
            return SimpleNamespace(scene=self.scene)

        self.c.call.side_effect = service

    def test_only_connector_and_this_batch(self):
        from scripts.task.jasmine_multi_point.contacts import allow_buds, entries, CONNECTOR, PREFIX

        before = entries(self.original)
        updated = allow_buds(self.original, 2)
        self.assertEqual(entries(self.original), before)
        after = entries(updated)
        self.assertTrue(all(after[k] == v for k, v in before.items()))
        self.assertEqual(
            {k for k, v in after.items() if v and k not in before},
            {
                (a, b)
                for name in [PREFIX + '1', PREFIX + '2']
                for a, b in [(name, CONNECTOR), (CONNECTOR, name)]
            },
        )
        with self.assertRaises(RuntimeError):
            allow_buds(updated, 1)
        self.original.default_entry_names = ['camera']
        self.original.default_entry_values = [False]
        with self.assertRaises(RuntimeError):
            allow_buds(self.original, 1)
        self.original.default_entry_names = []
        self.original.default_entry_values = []
        self.original.entry_values[1].enabled.pop()
        with self.assertRaises(RuntimeError):
            allow_buds(self.original, 1)

    def test_restores_on_cancel_without_monitor(self):
        from scripts.task.jasmine_multi_point.contacts import contact_policy

        log = Mock()
        with self.assertRaisesRegex(RuntimeError, 'cancel'):
            with contact_policy(self.c, log, {}, 1, True, False):
                self.assertEqual(len(self.scene.allowed_collision_matrix.entry_names), 4)
                self.c.scene.get.side_effect = RuntimeError('monitor')
                raise RuntimeError('cancel')
        self.assertEqual(self.scene.allowed_collision_matrix, self.original)
        log.event.assert_called_with('soft_buds_restored')

    def test_default_and_guard(self):
        from scripts.task.jasmine_multi_point.contacts import contact_policy

        with contact_policy(self.c, Mock(), {}, 1, False, False):
            pass
        self.c.scene.apply.assert_not_called()
        self.c.task_gate_closed = False
        with self.assertRaises(RuntimeError), contact_policy(self.c, Mock(), {}, 1, True, False):
            self.fail()
        self.c.call.assert_not_called()


class StartupDiagnosticsTests(unittest.TestCase):
    def test_can_preflight_uses_configured_port(self):
        from unittest.mock import patch
        from scripts.task.jasmine_multi_point import startup

        with patch.object(startup, 'load_driver_config', return_value={'can_port': 'can2'}), patch.object(
            startup, 'list_interfaces'
        ) as interfaces:
            for state, message in [
                (None, '未找到'),
                ((False, None, 'STOPPED', 2), 'can2 DOWN'),
                ((True, 1000000, 'BUS-OFF', 2), 'BUS-OFF'),
                ((True, 500000, 'ERROR-ACTIVE', 2), '1 Mbps'),
            ]:
                interfaces.return_value = {} if state is None else {'can2': state}
                with self.assertRaisesRegex(RuntimeError, message):
                    startup.require_can()
            interfaces.return_value = {'can2': (True, 1000000, 'ERROR-ACTIVE', 2)}
            startup.require_can()

    def test_driver_log_explains_nested_exit(self):
        from scripts.task.jasmine_multi_point.startup import wait_ready

        log = Mock()
        log.read_text.return_value = 'Failed to get firmware version\n[WARN] Device is DOWN.'
        process = Mock()
        process.poll.return_value = 0
        with self.assertRaisesRegex(RuntimeError, '机械臂驱动 CAN 接口处于 DOWN'):
            wait_ready(Mock(), process, lambda: False, stage='机械臂驱动', log_path=log)


class WristSceneTests(unittest.TestCase):
    def setUp(self):
        from scripts.task.jasmine_multi_point.frames import WristScene

        model = SimpleNamespace(transforms=lambda q: np.array([tcp_transform([q[0], 0, 0, 0, 0, q[1]])]))
        self.mount = tcp_transform([0.1, 0, 0.02, 0, 0.2, 0])
        self.guard = WristScene(model, np.eye(4), {'d405_link': self.mount})

    def scene(self, x=0.0, angle=0.0):
        from geometry_msgs.msg import TransformStamped
        from moveit_msgs.msg import PlanningScene
        from scripts.task.common.schema import JOINTS
        from scipy.spatial.transform import Rotation

        scene = PlanningScene()
        js = scene.robot_state.joint_state
        js.header.frame_id = 'world'
        js.name = list(reversed(JOINTS))
        js.position = [0.0, 0.0, 0.0, 0.0, angle, x]
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'd405_link', 'world'
        pose = tcp_transform([x, 0, 0, 0, 0, angle]) @ self.mount
        t, r = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = pose[:3, 3].tolist()
        r.x, r.y, r.z, r.w = Rotation.from_matrix(pose[:3, :3]).as_quat().tolist()
        scene.fixed_frame_transforms = [tf]
        return scene

    def test_only_verified_wrist_motion_is_equivalent(self):
        from scripts.task.common.planning_scene import fingerprint

        a, b = self.scene(), self.scene(0.15, 0.7)
        raw = fingerprint(b)
        self.assertNotEqual(fingerprint(a), raw)
        self.assertEqual(self.guard(a), self.guard(b))
        self.assertEqual(fingerprint(b), raw)

    def test_changed_or_missing_mount_and_bad_joint_snapshot_stop(self):
        from copy import deepcopy

        for change in ('missing', 'duplicate', 'wrong_child', 'shift', 'rotation', 'missing_joint', 'nan'):
            with self.subTest(change=change):
                scene = self.scene(0.1, 0.3)
                tfs = scene.fixed_frame_transforms
                if change == 'missing':
                    tfs.clear()
                elif change == 'duplicate':
                    tfs.append(deepcopy(tfs[0]))
                elif change == 'wrong_child':
                    tfs[0].child_frame_id = 'base_link'
                elif change == 'shift':
                    tfs[0].transform.translation.x += 0.001
                elif change == 'rotation':
                    tfs[0].transform.rotation.z += 0.001
                elif change == 'missing_joint':
                    scene.robot_state.joint_state.name.pop()
                else:
                    scene.robot_state.joint_state.position[0] = float('nan')
                with self.assertRaises((RuntimeError, ValueError)):
                    self.guard(scene)

    def test_other_tf_and_collision_edits_still_invalidate_plan(self):
        from geometry_msgs.msg import TransformStamped
        from moveit_msgs.msg import CollisionObject, AttachedCollisionObject

        s = self.scene()
        other = TransformStamped()
        other.header.frame_id = 'd405_unregistered'
        s.fixed_frame_transforms.append(other)
        before = self.guard(s)
        other.transform.translation.z = 0.01
        self.assertNotEqual(before, self.guard(s))
        for change in ('obstacle', 'attachment', 'allowed'):
            s = self.scene()
            before = self.guard(s)
            if change == 'obstacle':
                s.world.collision_objects.append(CollisionObject(id='jasmine_multi_point/bud_2'))
            elif change == 'attachment':
                s.robot_state.attached_collision_objects.append(AttachedCollisionObject(link_name='link6'))
            else:
                s.allowed_collision_matrix.default_entry_names = ['link6']
                s.allowed_collision_matrix.default_entry_values = [True]
            self.assertNotEqual(before, self.guard(s))


class WidePreviewTests(unittest.TestCase):
    def test_rviz_starts_with_left_dock_hidden_and_preview_active(self):
        from scripts.task.jasmine_multi_point.preview import configure_display

        entries = [
            {'Class': 'moveit_rviz_plugin/MotionPlanning', 'Planning Request': {}, 'Enabled': True},
            {'Class': 'moveit_rviz_plugin/Trajectory', 'Enabled': True},
            {'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True},
        ]
        display = {
            'Window Geometry': {'Width': 1100, 'Height': 680},
            'Panels': [{'Name': 'Displays'}, {'Name': 'Views'}],
            'Visualization Manager': {'Displays': [{'Displays': entries}], 'Views': {'Current': {}}},
        }
        configure_display(display)
        self.assertIs(display['Window Geometry']['Hide Left Dock'], True)
        # Jazzy also restores Qt's dock visibility from its saved window state.
        state = bytes.fromhex(display['Window Geometry']['QMainWindow State'])
        for name in ('MotionPlanning', 'Displays', 'Help', 'Views'):
            self.assertIs(display['Window Geometry'][name]['collapsed'], True)
            self.assertIn(name.encode('utf-16-be'), state)
        self.assertEqual(display['Window Geometry']['Width'], 1100)
        self.assertEqual([p['Name'] for p in display['Panels']], ['Displays', 'Views'])
        self.assertEqual(len(display['Visualization Manager']['Displays'][0]['Displays']), 3)
        self.assertTrue(all(item['Enabled'] for item in entries))

    def test_failed_return_drops_entire_pair_and_preserves_origin(self):
        from scripts.task.common.planning_scene import fingerprint
        from scripts.task.jasmine_multi_point.preview import preview
        from scripts.task.jasmine_multi_point.visit import select_targets
        from scripts.task.jasmine_multi_point.perception.surface import Surface
        from scripts.task.common.moveit_client import PlanningError
        from moveit_msgs.msg import MoveItErrorCodes, PlanningScene, DisplayTrajectory

        q = [0.0] * 6
        obs = [
            Bud(Surface(1, np.array([x, 0, 0.253]), k), np.array([100, 120]))
            for k, x in enumerate([-0.058, -0.130])
        ]
        queue, _ = select_targets(obs, np.eye(4), np.eye(4))
        c = Mock(settings={'start_tolerance_rad': 0.003, 'joint_tolerance_rad': 0.01}, allow_execution=False)
        c.scene_fingerprint = fingerprint
        c.current.return_value.q = q
        c.scene.apply.return_value = c.scene.get.return_value = PlanningScene()
        c.preview_message = DisplayTrajectory()
        c.plan.side_effect = [
            ('discard', [0.1] * 6, 1),
            PlanningError(MoveItErrorCodes(val=-1)),
            ('out', [0.2] * 6, 1),
            ('back', q, 1),
        ]
        preview(c, Mock(), {}, obs, queue, q, np.eye(4), True)
        c.publish_plan.assert_called_once_with(q, ['out', 'back'])
        self.assertEqual(c.plan.call_args_list[2].args[1], q)
        c.execute.assert_not_called()
        markers = c.target_message.markers
        self.assertEqual([m.text for m in markers if m.text], ['O  +Z', 'P1 x', 'P2'])
        self.assertEqual(sum(m.ns == 'jasmine/axes' for m in markers), 6)
        self.assertAlmostEqual(next(m.pose.position.z for m in markers if m.ns == 'jasmine/mouth'), 0.243)
        c.allow_execution = True
        with self.assertRaisesRegex(RuntimeError, '执行通道'):
            preview(c, Mock(), {}, obs, queue, q, np.eye(4), True)

    def test_mount_keeps_factory_optical_transform(self):
        from scripts.task.jasmine_multi_point.frames import mount_transform

        link = tcp_transform([0, -0.060, 0.082, 0, 0, 0])
        hand = tcp_transform([0.021, -0.005, 0.002, 0.2, 0.7, 0.1])
        root = tcp_transform([0.00001, 0, 0.00001, -1.57, 0, -1.57])
        np.testing.assert_allclose(mount_transform(link, hand, root) @ root, link @ hand, atol=1e-9)
