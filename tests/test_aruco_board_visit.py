"""Four-board RGB-D and scheduling regressions; no ROS, driver or camera."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.aruco_board_visit.configuration import (
    DEFAULT, global_configuration, handeye, offset_matrix, prepare, tool_offset)
from scripts.task.aruco_board_visit.coordinator import Segment, VisitOrder
from scripts.task.aruco_board_visit.perception import (
    Board, Camera, Detector, LocalReference, Observations, alignment, angle_deg, depth_array, joints_at,
    pnp_candidates, square_corners, tcp_goal)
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
        self.assertAlmostEqual(accepted[100].center[0], .1203333333)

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
                       frame_id='wide_optical', reference_frame='link6', extrinsic_file='wide.json')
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

    def test_reference_moves_continuously_when_the_goal_changes(self):
        pose = np.array([0., 0., 0., 0., 0., 0., 1.])
        speed, acceleration = (.03, .16), (.12, .6)
        reference = LocalReference(pose, 0., speed, acceleration, .05)
        for i in range(1, 181):
            goal = pose.copy()
            goal[0] = .02 if i < 80 else -.02
            goal[3:] = Rotation.from_rotvec([0., 0., .14 if i < 80 else -.14]).as_quat()
            before = reference.velocity.copy()
            reference.update(goal, i/100)
            for axes, speed_limit, acceleration_limit in zip((slice(0, 3), slice(3, 6)), speed, acceleration):
                self.assertLessEqual(np.linalg.norm(reference.velocity[axes]), speed_limit+1e-10)
                self.assertLessEqual(np.linalg.norm(reference.velocity[axes]-before[axes]),
                                     acceleration_limit/100+1e-10)
        self.assertLess(reference.pose[0], 0.)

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
    def test_global_pnp_near_head_on_marker(self):
        camera = Camera(640, 480, np.array([[440., 0., 319.5], [0., 440., 239.5], [0., 0., 1.]]), np.zeros(5))
        center = np.array([0., 0., .38])
        for pitch in (0., .01, 7.):
            orientation = Rotation.from_euler('xyz', [180., pitch, 0.], degrees=True).as_matrix()
            pixels = camera.project(square_corners(.05) @ orientation.T+center)
            poses = pnp_candidates(100, 20., pixels, camera, .05, 2.)
            chosen = min(poses, key=lambda pose: pose.reprojection_px)
            self.assertLess(np.linalg.norm(chosen.center-center), .002)
            self.assertLess(angle_deg(chosen.normal, orientation[:, 2]), 2.)

    def test_real_decoder_and_depth_plane_with_holes_and_outliers(self):
        import cv2
        settings = config()
        camera = Camera(640, 480, np.array([[440., 0., 319.5], [0., 440., 239.5], [0., 0., 1.]]),
                        np.zeros(5))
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
        self.assertFalse(rejected)
        self.assertEqual([item.id for item in coarse], [100])
        self.assertLess(np.linalg.norm(coarse[0].center-tag.center), .003)
        self.assertLess(angle_deg(coarse[0].normal, normal), 5.)
        aligned = ((normal @ tag.center)/(rays @ normal)).reshape(rendered.shape)
        fused, rejected = detector.coarse(rendered, camera, 23., aligned)
        self.assertFalse(rejected)
        self.assertGreater(fused[0].inliers, 0)
        self.assertLess(np.linalg.norm(fused[0].center-tag.center), .001)


if __name__ == '__main__':
    unittest.main()
