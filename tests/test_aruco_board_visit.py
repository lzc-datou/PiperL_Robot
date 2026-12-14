"""Four-board RGB-D and scheduling regressions; no ROS, driver or camera."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.aruco_board_visit.configuration import (
    DEFAULT, global_configuration, handeye, offset_matrix, prepare, tool_offset)
from scripts.task.aruco_board_visit.coordinator import Segment, VisitOrder
from scripts.task.aruco_board_visit.perception import (
    Board, Camera, Detector, Observations, alignment, angle_deg, depth_array, joints_at,
    square_corners, tcp_goal)
from scripts.task.aruco_board_visit.simulation import FixedBoards
from scripts.task.servo_tracking.core import RobotModel

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT/'piperl_ws/src/agx_arm_ros/src/agx_arm_description/agx_arm_urdf/piper_l/urdf/piper_l_description.urdf'


def config():
    return prepare(DEFAULT, 'sim', False)[0]


def board(marker_id, x, stamp=20.):
    center = np.array([x, 0., .30])
    corners = center+np.array([[-.025, -.025, 0.], [.025, -.025, 0.],
                               [.025, .025, 0.], [-.025, .025, 0.]])
    return Board(marker_id, stamp, center, np.array([0., 0., -1.]), corners)


class NearApproach(unittest.TestCase):
    def test_velocity_approach_uses_shared_preset_and_preserves_task_limits(self):
        from scripts.task.servo_tracking.cartesian_control import load_control_config

        cfg, servo, local = prepare(DEFAULT, 'sim', False, velocity_servo=True)
        preset = load_control_config(ROOT/'scripts/task/servo_tracking/config/control_velocity.yaml')
        self.assertEqual(local['joint_command_mode'], 'mit_tracking')
        self.assertEqual(local['joint_jerk_limit'], preset['joint_jerk_limit'])
        self.assertEqual(local['gains'], preset['gains'])
        self.assertLessEqual(local['linear_speed'], cfg['local_linear_speed_mps'])
        self.assertLessEqual(cfg['local_position_deadband_m'], .0005)
        self.assertEqual(servo['default_speed_scale'], cfg['speed_scale_limit'])


    def test_visual_waypoint_rejects_amplification_of_board_normal_jitter(self):
        from scripts.task.aruco_board_visit.motion import local_waypoint
        from scripts.task.servo_tracking.core import pose_error
        actual = np.array([0., 0., .300, 0., 0., 0., 1.])
        goal = np.array([0., 0., .098, 0., 0., 0., 1.])
        changed = goal.copy()
        changed[:3] += [.006, .003, 0.]
        changed[3:] = Rotation.from_euler('x', 8., degrees=True).as_quat()
        step = local_waypoint(actual, goal)
        other = local_waypoint(actual, changed)
        self.assertAlmostEqual(np.linalg.norm(step[:3]-actual[:3]), .040)
        dp, dr = pose_error(step, other)
        self.assertLess(np.linalg.norm(dp), .004)
        self.assertLess(np.linalg.norm(dr), .035)
        # As measured feedback advances, the same update reaches the exact goal.
        for _ in range(12):
            actual = local_waypoint(actual, changed)
        np.testing.assert_allclose(actual, changed)

    def test_center_only_keeps_original_normal_deadline(self):
        from scripts.task.common.board_depth import CenterObservation
        tracker = Observations(config())
        for t in (20., 20.04, 20.08):
            tracker.update(t, [board(100, .2, t)])
        stamp = tracker.normal_stamps[100]
        for t in (20.12, 20.16, 20.20):
            observation = CenterObservation(100, t, np.array([.201, 0., .30]))
            tracked = tracker.update(t, [observation])[100]
            self.assertEqual(tracked.inliers, 0)
            self.assertEqual(tracker.normal_stamps[100], stamp)
        self.assertFalse(tracker.update(20.5, [CenterObservation(100, 20.5, observation.center)]))

    def test_three_depth_exposures_required_for_lock(self):
        from dataclasses import replace
        tracker = Observations(config())
        for stamp in (20., 20.04, 20.08):
            item = replace(board(100, .2, stamp), inliers=50)
            tracker.update(stamp, [item])
        self.assertTrue(tracker.stable_depth(item, 19.9))
        self.assertFalse(tracker.stable_depth(item, 20.0))
        self.assertFalse(tracker.stable_depth(replace(item, inliers=0), 19.9))

    def test_advance_requires_visible_lock_but_can_finish_after_leaving_view(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from dataclasses import replace
        from scripts.task.aruco_board_visit.motion import VisitNode
        locked = board(100, .2)
        tracker = SimpleNamespace(boards={100: locked}, stable_depth=Mock(return_value=True))
        node = SimpleNamespace(trackers={'local':tracker}, clock=lambda:20.1, locked=locked,
                               order=SimpleNamespace(current=100), local_after=19.9, settings=config())
        VisitNode.verify_lock(node, True)
        tracker.boards.clear()
        with self.assertRaises(ValueError):
            VisitNode.verify_lock(node, True)
        VisitNode.verify_lock(node, False)
        tracker.boards[100] = replace(locked, center=locked.center + [.02, 0, 0])
        with self.assertRaises(ValueError):
            VisitNode.verify_lock(node, False)

    def test_locked_stroke_distance_and_direct_handoff(self):
        from unittest.mock import Mock
        from types import SimpleNamespace as NS
        from scripts.task.aruco_board_visit.motion import VisitNode
        b = board(100, .2)
        tracker = NS(boards={100:b}, stable_depth=lambda *args:True)
        settings = dict(config(), target_distance_m=.050)
        node = NS(trackers={'local':tracker}, order=NS(current=100), locked=b, clock=lambda:20.1,
                  local_after=19.9, settings=settings, stroke=Mock(), event=Mock())
        q = np.zeros(6)
        actual = tcp_goal(b, .102)
        with self.assertRaises(ValueError):
            VisitNode.begin_advance(node, q, actual)
        actual = tcp_goal(b, .099)
        VisitNode.begin_advance(node, q, actual)
        kind, _, target = node.stroke.call_args.args
        self.assertEqual(kind, 'advance')
        np.testing.assert_allclose(target, tcp_goal(b, .050))
        node.segment = NS(request=NS(kind='advance'))
        node.model = NS(pose=lambda _: target)
        node.finish_visit = Mock()
        node.order.update_goal = Mock()
        node.stroke.reset_mock()
        VisitNode.after_path(node, q)
        self.assertEqual(node.board_result['status'], 'visited')
        node.stroke.assert_not_called()
        node.finish_visit.assert_called_once_with(q)
        node.order.update_goal.assert_called_once_with(b, 'local', 'locked_geometry')

    def test_partial_straight_path_is_rejected(self):
        import time
        from types import SimpleNamespace as NS
        from unittest.mock import Mock
        from scripts.task.aruco_board_visit.planning import Planner, Work
        callback, future = Mock(), Mock()
        future.done.return_value = True
        future.result.return_value = NS(error_code=NS(val=1), fraction=.98)
        request = NS(scene='current', kind='advance')
        work = Work(request, callback, [], time.monotonic()+5., future=future, stage='straight')
        planner = Planner.__new__(Planner)
        planner.jobs = {'foreground':work}
        planner.scene = NS(revision='current', fresh=lambda:True)
        planner.poll()
        self.assertFalse(planner.jobs)
        self.assertIsNone(callback.call_args.args[1])
        self.assertIn('0.980', callback.call_args.args[2])

    def test_printed_stand_geometry_readback(self):
        from dataclasses import replace
        from moveit_msgs.msg import PlanningScene
        from scripts.task.aruco_board_visit.planning import board_boxes, verify_box, unaffected_fingerprint
        from scripts.task.common.planning_scene import fingerprint
        b = replace(board(100, .2), normal=np.array([0., -1., 0.]))
        boxes = board_boxes(b, [.07, .08, .01], None, 0.)
        self.assertEqual(len(boxes), 3)
        scene = PlanningScene()
        before = fingerprint(scene)
        scene.world.collision_objects = boxes
        for box in boxes:
            verify_box(scene, box, {'base_link'})
        self.assertEqual(unaffected_fingerprint(scene, {box.id for box in boxes}), before)
        self.assertNotEqual(fingerprint(scene), before)

class Tabletop(unittest.TestCase):
    def test_table_covers_workspace_without_optional_obstacles(self):
        settings = config()
        scene = settings['scene']
        self.assertTrue(scene['enabled'])
        table, = scene['objects']
        self.assertEqual((table['id'], table['shape'], table['frame_id']), ('tabletop', 'box', 'base_link'))
        self.assertEqual(table['dimensions_m'][:2], [4., 4.])
        top = table['position_m'][2] + table['dimensions_m'][2] / 2
        self.assertAlmostEqual(top, settings['tabletop_z_m'] + .020)


class Scheduling(unittest.TestCase):
    def setUp(self):
        self.settings = config()
        self.events = []
        self.order = VisitOrder(self.settings, lambda event, **fields: self.events.append((event, fields)),
                                self.estimate_joints, self.travel_time)
        self.start = np.array([0., 1.2, -1.1, 0., .8, 0.])
        self.order.anchor(self.start, 'scene-a')
        self.order.current = 200
        self.order.observe({300: board(300, .23)})

    @staticmethod
    def estimate_joints(start, observed):
        estimate = start.copy()
        estimate[0] = observed.center[0]
        return estimate

    @staticmethod
    def travel_time(start, goal):
        return abs(goal[0]-start[0])

    def request(self):
        return self.order.next_request(self.start, 100.)

    def ready(self, request):
        goal = request.goal_q if request.board is None else self.estimate_joints(self.start, request.board)
        leg = Segment(request, goal, object(), 2., 100.)
        self.order.complete(request, leg)
        return leg

    def test_discovery_during_initial_move_excludes_prestart_frames(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from scripts.task.aruco_board_visit.motion import VisitNode
        node = SimpleNamespace(active=True, phase='observation_move', capture_after=21., began_visit=False,
            settings=self.settings, order=self.order, queue_event=Mock(), write=Mock(), observation_logs=None,
            camera_pose=lambda *_:(np.eye(4), .005), trackers={k:Observations(self.settings) for k in ('global','local')})
        for stamp in (20.93, 20.96, 21.00, 21.03):
            node.clock = lambda: stamp+.04
            VisitNode.on_image(node, 'global', stamp, [board(100, .31, stamp)], {})
        self.assertNotIn(100, self.order.goals)
        VisitNode.on_image(node, 'global', 21.06, [board(100, .31, 21.06)], {})
        self.assertIn(100, self.order.pending())

    def test_next_visit_plans_from_measured_near_pose(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from scripts.task.aruco_board_visit.motion import VisitNode
        old = self.ready(self.request())
        measured = self.start + .1
        node = SimpleNamespace(order=self.order, retry_target=None, board_result=dict(status='visited'),
                               planner=Mock(), scene=SimpleNamespace(revision='scene-a'), stage=Mock())
        VisitNode.finish_visit(node, measured)
        self.assertEqual(self.order.finished[200]['status'], 'visited')
        self.assertFalse(self.order.ready)
        req = self.request()
        self.assertEqual(req.key, old.request.key)
        np.testing.assert_array_equal(req.start_q, measured)
        self.assertFalse(self.order.applicable(old.request))

    def test_scene_change_reuses_ik_seed_but_requires_new_plan(self):
        previous = self.ready(self.request())
        self.order.anchor(self.start, 'scene-b')
        self.assertIsNone(self.order.select(self.start, 'scene-b', 101.))
        new = self.request()
        self.assertEqual(new.scene, 'scene-b')
        np.testing.assert_array_equal(new.ik_seed, previous.goal_q)
        np.testing.assert_array_equal(new.start_q, self.start)

    def test_observation_with_no_viable_next_leg_finishes_without_waiting(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from scripts.task.aruco_board_visit.motion import VisitNode
        self.order.complete(self.request(), None, 'no ik')
        node = SimpleNamespace(phase='handoff', order=self.order, observation_q=self.start,
            scene=SimpleNamespace(revision='scene-a', sync_boards=lambda _:False),
            can_handoff=lambda:True, stage=Mock(), planner=Mock(), summary=Mock())
        VisitNode.handoff(node, self.start)
        self.assertEqual(node.stage.call_args.args[0], 'complete')
        self.assertEqual(node.summary.call_args.args[0], 'partial')
        self.assertEqual(self.order.finished[300]['reason'], 'no ik')

    def test_new_board_running_late_keeps_original_plan(self):
        old = self.ready(self.request())
        self.order.observe({400: board(400, .07)})
        new_work = self.request()
        self.assertEqual(new_work.key, ('visit', 400))
        self.assertEqual(self.order.current, 200)
        self.assertIs(self.order.select(self.start, 'scene-a', 101.), old)
        self.order.lock(old, 'scene-a')
        self.ready(new_work)
        self.assertEqual(self.order.current, 300)
        self.assertEqual(self.order.pending(), [400])
        self.assertFalse(self.order.ready)

    def test_new_plan_ready_at_same_handoff_is_selected(self):
        old = self.ready(self.request())
        self.order.observe({400: board(400, .07)})
        new = self.ready(self.request())
        self.assertIs(self.order.select(self.start, 'scene-a', 101.), new)
        self.assertIs(self.order.ready[('visit', 300)], old)

    def test_reject_wrong_start_wrong_scene_and_expired(self):
        self.ready(self.request())
        for actual, scene, now in ((self.start+.006, 'scene-a', 101.), (self.start, 'scene-b', 101.),
                                   (self.start, 'scene-a', 125.)):
            self.assertIsNone(self.order.select(actual, scene, now))

    def test_target_change_invalidates_only_its_plan(self):
        old = self.ready(self.request())
        self.order.observe({400: board(400, .07)})
        new = self.request()
        self.order.observe({400: board(400, .09, 21.)})
        self.assertEqual(self.order.versions[400], 1)
        for stamp in (21.03, 21.06):
            self.order.observe({400: board(400, .09, stamp)})
        self.ready(new)
        self.assertIs(self.order.select(self.start, 'scene-a', 101.), old)
        self.assertEqual(self.request().board_revision, 2)

    def test_stop_discards_late_plan_and_duplicate_board(self):
        work = self.request()
        self.order.finish_board(dict(status='visited'))
        self.order.observe({200: board(200, .12), 300: board(300, .23, 21.)}, [200, 300])
        self.assertEqual(self.order.pending(), [300])
        self.assertEqual([name for name, _ in self.events].count('queued'), 1)
        self.order.invalidate()
        self.ready(work)
        self.assertIsNone(self.order.select(self.start, 'scene-a', 101.))

    def test_return_route_is_ready_before_undiscovered_boards(self):
        self.order.goals.clear()
        observation_q = self.start+.2
        work = self.order.next_request(observation_q, 100.)
        self.assertEqual(work.kind, 'return')
        self.assertTrue(np.allclose(work.goal_q, observation_q))
        ready = self.ready(work)
        self.assertIs(self.order.select(self.start, 'scene-a', 101.), ready)

    def test_route_scores_the_full_suffix(self):
        self.order.observe({400: board(400, .42), 100: board(100, -.25)})
        self.assertEqual(self.order.ranked(), (100, 300, 400))
        self.assertEqual(self.request().key, ('visit', 100))

    def test_global_confirmation_cannot_move_a_local_goal(self):
        self.order.observe({100: board(100, -.2)}, source='global')
        self.order.observe({100: board(100, -.1, 20.05)}, source='local')
        self.order.observe({100: board(100, -.2, 20.08)}, source='global')
        self.assertEqual(self.order.sources[100], 'local')
        self.assertAlmostEqual(self.order.goals[100].center[0], -.1)
        self.assertEqual(self.order.versions[100], 2)

    def test_discover_new_target_after_the_known_batch(self):
        self.order.finish_board(dict(status='visited'))
        self.order.current = 300
        self.order.finish_board(dict(status='visited'))
        self.assertIsNone(self.request())
        self.assertEqual(self.order.missing(), [100, 400])
        self.order.observe({400: board(400, .07), 300: board(300, .23, 21.)})
        self.assertEqual(self.order.pending(), [400])
        self.assertEqual(self.request().key, ('visit', 400))


class Geometry(unittest.TestCase):
    def test_confirmation_uses_distinct_frames_and_stable_base_coordinates(self):
        tracker = Observations(config())
        for t in (20., 20., 20.03):
            self.assertFalse(tracker.update(t, [board(100, .12, t)]))
        accepted = tracker.update(20.06, [board(100, .121, 20.06)])
        self.assertEqual(list(accepted), [100])
        self.assertAlmostEqual(accepted[100].center[0], .120)

    def test_pose_and_marker_centre_normal(self):
        tag = board(100, .12)
        goal = tcp_goal(tag, .2, roll=np.pi/2)
        self.assertTrue(np.allclose(goal[:3], [.12, 0., .10]))
        self.assertTrue(np.allclose(alignment(tag, goal), [.2, 0., 0.]))

    def test_interpolate_feedback_at_exposure(self):
        history = [(20., np.zeros(6)), (20.02, np.ones(6)*.2)]
        q, gap = joints_at(history, 20.005, .05)
        self.assertTrue(np.allclose(q, .05))
        self.assertAlmostEqual(gap, .02)
        for stamp, budget in ((20.03, .05), (20.01, .005)):
            with self.assertRaises(ValueError):
                joints_at(history, stamp, budget)

    def test_work_tcp_changes_lever_arm_without_changing_camera_pose(self):
        frame = 'handeye_d405_color_optical_frame'
        meta = dict(mode='eye_in_hand', base_frame='base_link', end_frame='tcp_link',
                    camera_frame=frame, transform='tcp_link_T_'+frame)
        ref_camera = offset_matrix([.04, -.02, .10, .12, -.20, .10])
        offset = [.01, .02, .06, .18, .09, -.12]
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'T_end_camera.json'
            path.write_text(json.dumps(ref_camera.tolist()))
            path.with_name('session.json').write_text(json.dumps(meta))
            camera, metadata = handeye(path, frame, offset, sim=False)
            self.assertTrue(np.allclose(offset_matrix(offset) @ camera, ref_camera))
            self.assertEqual(len(metadata['sha256']), 64)
            with self.assertRaises(ValueError):
                handeye(path, 'wrong_color_optical_frame', offset, sim=False)

    def test_global_extrinsic_uses_the_configured_camera_frame_and_mount(self):
        options = dict(config()['global_camera'], image_topic='/wide/image_raw', info_topic='/wide/camera_info',
                       aligned_depth_topic='/wide/depth', frame_id='wide_optical', reference_frame='link6', extrinsic_file='wide.json')
        transform = offset_matrix([.04, 0., .1, .13, 0., 0.])
        offset = [.01, .02, .06, .18, .09, -.12]
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'wide.json'
            path.write_text(json.dumps(dict(reference_frame='link6', camera_frame='wide_optical',
                                            transform=transform.tolist())))
            global_camera = global_configuration(options, Path(tmp), offset)
            self.assertEqual(global_camera['parent_frame'], 'tcp_link')
            self.assertTrue(np.allclose(offset_matrix(offset) @ global_camera['parent_T_camera'], transform))
            self.assertRaises(ValueError, global_configuration, dict(options, frame_id='other'), Path(tmp), offset)

    def test_task_reads_the_exported_tcp_calibration_profile(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'profile.yaml'
            path.write_text(json.dumps(dict(arm_type='piper_l', parent_frame='link6',
                                            position_m=[.015, -.025, .10], rpy_deg=[5., 0., -90.])))
            self.assertTrue(np.allclose(tool_offset(path, [0.]*6),
                                        [.015, -.025, .10, np.deg2rad(5.), 0., -np.pi/2]))

    def test_direct_pbvs_reverses_under_speed_and_acceleration_caps(self):
        from scripts.task.servo_tracking.cartesian_control import DirectPBVS
        control = prepare(DEFAULT, 'sim', False)[2]
        servo = DirectPBVS(control)
        actual = np.array([0., 0., 0., 0., 0., 0., 1.])
        previous = np.zeros(6)
        for i in range(150):
            target = actual.copy()
            target[0] = .2 if i < 75 else -.2
            velocity = servo.update(target, actual, .01*i, .01*i, .5)
            self.assertLessEqual(abs(velocity[0]), .5*control['linear_speed'])
            self.assertLessEqual(abs(velocity[0]-previous[0]), .01*control['linear_acceleration']+1e-12)
            previous = velocity
        self.assertLess(velocity[0], 0.)
        stopped = servo.update(target, actual, 1.5, 1.5, .5, remaining=(0., 0.))
        np.testing.assert_equal(stopped, np.zeros(6))

    def test_depth_encoding_honours_unit_stride_and_endianness(self):
        raw = np.array([[250, 275, 0], [400, 440, 0]], dtype='>u2')
        depth = depth_array(raw.tobytes(), 2, 2, 6, '16UC1', True, .001)
        self.assertTrue(np.allclose(depth, [[.25, .275], [.4, .44]]))

    @unittest.skipUnless(MODEL.exists(), 'git submodule update --init --recursive')
    def test_sim_discovers_boards_from_camera_pose(self):
        settings = config()
        model = RobotModel(MODEL.read_text(), tip='link6')
        q = np.asarray(settings['observation_q'])
        sim = FixedBoards(model, q, settings, np.eye(4))
        _, initial, _ = sim.capture_global(20.)
        self.assertEqual({seen.id for seen in initial}, {200, 400})
        for delta, ids in (([-.14, .05, 0., 0., 0., 0.], {100, 200}), ([.20, .06, 0., 0., 0., 0.], {300, 400})):
            wrist = q+np.asarray(delta)
            _, late, _ = sim.capture(20.03, wrist)
            self.assertEqual({seen.id for seen in late}, ids)
            for seen in late:
                visual = seen.in_frame(sim.wrist_pose(wrist))
                expected = next(candidate for candidate in sim.boards if candidate.id == seen.id)
                self.assertTrue(np.allclose(expected.center, visual.center))
                self.assertTrue(np.allclose(expected.normal, visual.normal))
        settings['sim_boards'] = [dict(item, id={200: 100, 100: 200}.get(item['id'], item['id']))
                                  for item in reversed(settings['sim_boards'])]
        relocated = FixedBoards(model, q, settings, np.eye(4))
        self.assertEqual({seen.id for seen in relocated.capture_global(21.)[1]}, {100, 400})


try:
    import cv2
except ImportError:
    cv2 = None


@unittest.skipUnless(cv2 is not None and hasattr(cv2, 'aruco'), 'OpenCV with ArUco required')
class RGBD(unittest.TestCase):
    @patch('cv2.solvePnPGeneric', side_effect=AssertionError('unexpected PnP'))
    @patch('cv2.solvePnP', side_effect=AssertionError('unexpected PnP'))
    def test_real_decoder_and_depth_plane_with_holes_and_outliers(self, *_):
        import cv2
        settings = config()
        camera = Camera(640, 480, np.array([[440., 0., 319.5], [0., 440., 239.5], [0., 0., 1.]]),
                        np.zeros(5))
        camera = Camera(camera.width, camera.height, camera.matrix, np.array([.08, -.03, .001, -.002, .003]))
        tag = board(100, .012)
        tilt = Rotation.from_euler('xy', [16., -12.], degrees=True).as_matrix()
        corners = (tag.corners-tag.center) @ tilt.T + tag.center
        normal = tilt @ tag.normal
        uv = camera.project(corners).astype(np.float32)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        encode = getattr(cv2.aruco, 'generateImageMarker', getattr(cv2.aruco, 'drawMarker', None))
        image = encode(dictionary, 100, 200)
        warp = cv2.getPerspectiveTransform(np.array([[0, 0], [199, 0], [199, 199], [0, 199]], np.float32), uv)
        rendered = cv2.warpPerspective(image, warp, (640, 480), borderValue=255)
        y, x = np.indices(rendered.shape)
        # The depth optical frame is translated by 8 mm. Use its own native depth image.
        extrinsic = offset_matrix([.008, .002, .004, .005, -.008, .004])
        rays = camera.rays(np.c_[x.ravel(), y.ravel()])
        rotated = rays @ extrinsic[:3, :3].T
        depths = ((normal @ (tag.center-extrinsic[:3, 3])) / (rotated @ normal)).reshape(rendered.shape)
        rng = np.random.default_rng(31)
        depths += rng.normal(0., .0004, depths.shape)
        depths[::7, ::3] = 0.
        depths[::5, 2::4] += .09
        found, rejected = Detector(settings).detect(rendered, depths, camera, camera, extrinsic, 20.)
        self.assertFalse(rejected)
        self.assertEqual([b.id for b in found], [100])
        self.assertLess(np.linalg.norm(found[0].center-tag.center), .001)
        self.assertLess(angle_deg(found[0].normal, normal), 1.)
        found, rejected = Detector(settings).detect(rendered, np.zeros_like(depths), camera, camera, extrinsic, 21.)
        self.assertFalse(found)
        self.assertIn(100, rejected)
        detector = Detector(settings)
        coarse, rejected = detector.coarse(rendered, camera, 22.)
        self.assertFalse(coarse)
        self.assertIn(100, rejected)
        from types import SimpleNamespace
        from scripts.task.aruco_board_visit.camera import RealSense
        wrist = SimpleNamespace(detector=detector, on_coarse=True, config=settings)
        color_msg = SimpleNamespace(encoding='mono8', width=640, height=480, step=640,
                                    data=rendered.tobytes())
        depth_msg = SimpleNamespace(encoding='16UC1', width=640, height=480, step=1280,
                                    is_bigendian=False, data=bytes(480*1280))
        stamp, local_result, coarse_result = RealSense.process(
            wrist, color_msg, depth_msg, camera, camera, extrinsic, 22.)
        self.assertEqual(stamp, 22.)
        self.assertIn(100, local_result[1])
        self.assertFalse(coarse_result[0])
        self.assertIn(100, coarse_result[1])
        depth_msg.data = (depths*1000).astype('uint16').tobytes()
        _, native, fused = RealSense.process(wrist, color_msg, depth_msg, camera, camera, extrinsic, 22.)
        self.assertFalse(fused[1])
        self.assertGreater(fused[0][0].inliers, 0)
        np.testing.assert_allclose(fused[0][0].normal, native[0][0].normal)
        aligned = ((normal @ tag.center)/(rays @ normal)).reshape(rendered.shape)
        fused, rejected = detector.coarse(rendered, camera, 23., aligned)
        self.assertFalse(rejected)
        self.assertGreater(fused[0].inliers, 0)
        self.assertLess(np.linalg.norm(fused[0].center-tag.center), .001)


if __name__ == '__main__':
    unittest.main()
