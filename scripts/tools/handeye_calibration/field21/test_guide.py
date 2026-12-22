"""Exercise the real capture and blind scoring paths with in-memory ROS messages only."""
import contextlib
import io
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, JointState

from chessboard import object_grid, ordered_corners, solve_pose
from collector import atomic_json, create_pose_from_martix, stamp_ns
from field21 import guide
from field21.guide import GuidedSampler
from tests_sampling import FRAME, ready_candidate, sampler, stamped

# Models are only used in this offline test to generate synthetic observations.
sys.path.insert(0, str(guide.STUDY / 'src'))
import field
from layout import project


def joint_at(node, message, q):
    key = stamp_ns(message)
    node.joints = {key: JointState(name=[f'joint{i}' for i in range(1, 7)], position=q.tolist())}


def synthetic_sample(node):
    """Render new targets and replay stationary windows. Do not use live feedback or saved images."""
    i = len(node.accepted_samples)
    label = field.ORDER[i]
    q = field.ANGLES[label].copy()
    if label in field.ORDER[:i]:
        q[0] += 0.05 * field.DEG
    model = field.CANDIDATES[-1]
    camera = field.trial_fk(q, model)[0] @ model.X
    grid = np.rint(project(camera)[0] * 4).astype(np.int32).reshape(13, 10, 2)
    canvas = np.full((field.HEIGHT * 4, field.WIDTH * 4), 220, np.uint8)
    for r in range(12):
        for c in range(r % 2, 9, 2):
            square = grid[[r, r, r+1, r+1], [c, c+1, c+1, c]]
            cv2.fillConvexPoly(canvas, square, 30)
    grey = cv2.resize(canvas, (field.WIDTH, field.HEIGHT), interpolation=cv2.INTER_AREA)
    grey = cv2.GaussianBlur(grey, (5, 5), 0.8)
    corners = ordered_corners(grey, (8, 11))
    rotation, xyz, _ = solve_pose(object_grid((8, 11), 0.015), corners, field.K, field.D)
    t = 1_800_000_000 + 4 * i
    exposure = t + 1.105
    marker = stamped(PoseStamped(), exposure, FRAME)
    marker.pose = create_pose_from_martix(xyz.reshape(3, 1), rotation)
    image = node.bridge.cv2_to_imgmsg(cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR), encoding='bgr8')
    node.images = {stamp_ns(marker): stamped(image, exposure, FRAME)}
    node.infos = {stamp_ns(marker): stamped(CameraInfo(**field.CAPTURE), exposure, FRAME)}
    joint_at(node, marker, q)
    nominal = field.planar(q)[0]
    node.robots.clear()
    node.robot_stamp_revisions.clear()
    for j in range(58):
        robot = stamped(PoseStamped(), t + j * 0.02, 'base_link')
        robot.pose = create_pose_from_martix(nominal[:3, 3:4] / 1000, nominal[:3, :3])
        node._cache_robot(robot)
    return node._sample_candidate(marker, t, exposure + 0.05)


class GuideTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = guide.read_plan()

    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix='handeye-validate21-')
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.folder = self.root / 'scripts/tools/handeye_calibration/results/20261220_100000_000000'
        self.folder.mkdir(parents=True)
        self.node = object.__new__(GuidedSampler)
        self.node.__dict__.update(vars(sampler(self.folder)))
        self.node.plan = self.plan
        self.node.agx_arm_topic = '/piper_servo/feedback/tcp_pose'
        self.node._write_samples()
        self.log = self.enterContext(contextlib.redirect_stdout(io.StringIO()))
        self.enterContext(patch.object(guide.rclpy, 'ok', return_value=True))

    def test_locked_plan(self):
        expected = 'R1 R2 R3 V01 V02 V03 V02 V04 V05 V06 V07 V08 V09 V10 V11 V12 V11 V13 V14 V15 R1'
        self.assertEqual(' '.join(self.plan['order']), expected)
        self.assertEqual(guide.settings()['validate21']['lock_sha256'], guide.LOCK_SHA)
        for i in (6, 16):
            self.assertIn('反向返回', guide.instruction(self.plan, i))
        self.assertIn('回到起点', guide.instruction(self.plan, 20))
        with patch.object(guide, 'LOCK_SHA', 'changed'), self.assertRaises(ValueError):
            guide.read_plan()

    def test_wrong_or_missing_feedback_before_image_write(self):
        marker = ready_candidate(self.node)
        self.node.joints = {}
        with self.assertRaisesRegex(ValueError, '六轴反馈'):
            self.node._sample_candidate(marker, 100, 101.15)
        q = field.ANGLES['R1'].copy()
        q[2] += 0.51 * field.DEG
        joint_at(self.node, marker, q)
        with self.assertRaisesRegex(RuntimeError, 'J3'):
            self.node._sample_candidate(marker, 100, 101.15)
        self.assertFalse((self.folder / 'images').exists())
        q[2] -= 0.02 * field.DEG
        joint_at(self.node, marker, q)
        self.node._sample_candidate(marker, 100, 101.15)
        self.assertEqual(len(list(self.folder.glob('images/*.png'))), 1)

    def test_cancel_does_not_fit_delete_or_score(self):
        with patch('builtins.input', side_effect=['q', 'g V02', 'l', 'd 0', 'c']), \
                patch.object(self.node, 'subscribe_message') as receive, patch.object(guide, 'offline_check') as judge:
            self.node.collect()
        receive.assert_not_called()
        judge.assert_not_called()
        self.assertEqual(field.load(self.folder / 'samples.json'), [])

    def test_stop_on_failed_pilot_preserves_sample(self):
        with patch('builtins.input', return_value='') as enter, \
                patch.object(self.node, 'subscribe_message', side_effect=lambda: synthetic_sample(self.node)), \
                patch.object(guide.subprocess, 'run', return_value=guide.subprocess.CompletedProcess([], 2)), \
                self.assertRaisesRegex(ValueError, '停止'):
            self.node.collect()
        self.assertEqual(enter.call_count, 1)
        self.assertEqual(field.load(self.folder / 'samples.json')[0]['repeat_group'], 'R1')

    def test_noninteractive_input_denied_before_ros(self):
        with patch.object(guide.sys.stdin, 'isatty', return_value=False), \
                patch.object(guide.rclpy, 'init') as init, self.assertRaisesRegex(ValueError, '交互'):
            guide.start(guide.settings(), self.plan)
        init.assert_not_called()

    def test_new_session_manual_exit(self):
        meta = guide.settings()
        with patch.object(guide, 'RESULT_ROOT', self.root), \
                patch.object(guide.sys.stdin, 'isatty', return_value=True), \
                patch.object(guide.rclpy, 'init'), patch.object(guide.rclpy, 'try_shutdown') as shutdown, \
                patch.object(guide, 'GuidedSampler', return_value=self.node) as create, \
                patch.object(self.node, 'configure_feedback'), patch.object(self.node, 'destroy_node'), \
                patch('builtins.input', return_value='c'), patch.object(self.node, 'subscribe_message') as receive:
            guide.start(meta, self.plan)
        receive.assert_not_called()
        shutdown.assert_called_once()
        self.assertEqual(field.load(create.call_args.args[0] / 'session.json'), meta)

    def test_all_21_real_sampler_and_score(self):
        # Exercise the original scorer's CLI in a temporary workspace so a
        # synthetic session never appears in the robot's results directory.
        study = self.root / 'outputs' / guide.STUDY.name
        shutil.copytree(guide.STUDY / 'src', study / 'src')
        for name in ['sim', 'protocol.md', 'field_protocol.md', 'challenger.md',
                     'freeze.json', 'challenger.json', 'field_lock.json',
                     'freeze.sha256', 'challenger.sha256', 'field_lock.sha256']:
            (study / name).symlink_to(guide.STUDY / name)
        (self.root / 'piperl_ws').symlink_to(guide.ROOT / 'piperl_ws')
        for name in (field.ABC, field.TRAIN):
            (self.folder.parent / name).symlink_to(guide.RESULT_ROOT / name)
        self.enterContext(patch.object(guide, 'SCORER', study / 'src/field.py'))
        meta = guide.settings()
        meta.update(robot_pose_topic=self.node.agx_arm_topic, robot_pose_topic_requested='auto')
        atomic_json(self.folder / 'session.json', meta)
        attempts = []

        def receive():
            n = len(self.node.accepted_samples)
            attempts.append(n)
            if n in (0, 6, 16, 20) and attempts.count(n) == 1:
                raise RuntimeError('模拟未停稳')
            return synthetic_sample(self.node)

        # Keep hypothetical accuracy values out of the operator's terminal.
        run = guide.subprocess.run
        def quiet_run(*args, **kwargs):
            kwargs['stdout'] = guide.subprocess.DEVNULL
            return run(*args, **kwargs)

        with patch('builtins.input', return_value='') as enter, \
                patch.object(self.node, 'subscribe_message', side_effect=receive), \
                patch.object(guide.subprocess, 'run', side_effect=quiet_run), \
                patch.object(guide, 'offline_check', wraps=guide.offline_check) as judge:
            self.node.collect()
        self.assertEqual(enter.call_count, 25)
        self.assertEqual([c.args[0] for c in judge.call_args_list], ['pilot', 'pilot', 'score'])
        rows = field.load(self.folder / 'samples.json')
        self.assertEqual([s['repeat_group'] for s in rows], field.ORDER)
        self.assertEqual(len(list(self.folder.glob('images/*.png'))), 21)
        self.assertFalse((self.folder / 'T_end_camera.json').exists())
        out = self.folder / 'analysis/goal_20261216_blind'
        for n in (1, 3):
            pilot = field.load(out / f'pilot_{n}.json')
            self.assertEqual(pilot['observations'], n)
            self.assertNotIn('scores', pilot)
        result = field.load(out / 'final.json')
        self.assertFalse(result['errors'])
        self.assertNotIn('review', result)
        self.assertEqual(result['scores']['results']['M1']['n'], 15)
        self.assertTrue((out / 'final.md').exists())
