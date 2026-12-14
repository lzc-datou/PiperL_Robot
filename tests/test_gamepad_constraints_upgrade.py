"""Deterministic Cartesian jog regressions, with no ROS graph or physical devices."""
from dataclasses import replace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.cartesian_jog import tangent_velocity
from scripts.tools.gamepad_control.jog_constraints import brake
from tests.test_gamepad_backend import CONFIG, URDF, RobotModel, TcpProfile, backend, load_config


CAMERA = TcpProfile('offset-camera', (.002877, -.054, .086246), (0., 0., 0.))
J4_POSE = np.deg2rad([44.647, 86.358, -44.399, 126.095, 25.413, -132.771])
HOME = np.array([0., 1.4, -1.2, .3, 1., 0.])


class CartesianConstraintTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_config(CONFIG)
        cls.model = RobotModel(URDF.read_text(), tip='link6', tip_offset=CAMERA.model_offset())
        cls.dt = 1. / cls.config['rate']

    def setUp(self):
        # Isolate path tests from host load. The deadline has its own test below.
        timer = patch('scripts.task.servo_tracking.gamepad_backend.time.perf_counter', return_value=1.)
        self.clock = timer.start()
        self.addCleanup(timer.stop)

    def robot(self, axis, policy='strict', speed=.2):
        st = backend('ACTIVE')
        st.selection.select('cartesian_axis', axis)
        st.selection.set_speed(speed)
        st.active_tcp, st.model = CAMERA, self.model
        st.gp = dict(st.gp, cartesian_policy=policy, roll_budget_deg=5.)
        st.config = dict(self.config)
        for k in ('joint_speed', 'joint_acceleration'):
            st.config[k] = min(st.config[k], st.gp[k])
        st.velocity_config = st.config.copy()
        st.latched_bound = 0
        return st

    def step(self, st, q, tick, sign=1.):
        now = 100. + tick*self.dt
        st.input = replace(st.input, axes=(0., -sign, 0., 0.), lb=True, received_at=now)
        v = st._cartesian_velocity(q, now)
        self.assertIsNotNone(v)
        self.assertTrue(np.isfinite(v).all())
        self.assertLessEqual(max(abs(v-np.asarray(st.last_jog))), st.config['joint_acceleration']*self.dt+1e-8)
        st.last_jog = v
        q += self.dt*v
        return v

    def test_signed_tangent_and_direct_reversal(self):
        # Even after reversal only velocities of the old sign may be feasible.
        v = tangent_velocity(np.zeros(2), np.array([-2., 1.]), np.array([.14, -.10]), np.array([.18, -.06]))
        np.testing.assert_allclose(v, [.14, -.07])
        for axis in (3, 6):
            with self.subTest(axis=axis):
                st, q = self.robot(axis, speed=.5), HOME.copy()
                path = [q.copy()]
                for i in range(180):
                    self.step(st, q, i, 1. if i < 65 else -1.)
                    path.append(q.copy())
                poses = self.model.transforms(np.array(path))
                offsets = poses[:, :3, 3]-poses[0, :3, 3]
                if axis == 3:
                    progress = offsets[:, 2]
                    offsets = offsets[:, :2]
                else:
                    progress = Rotation.from_matrix(poses[:, :3, :3] @ poses[0, :3, :3].T).as_rotvec()[:, 2]
                self.assertGreater(progress[65], .01)
                self.assertGreater(max(progress)-progress[-1], .01)
                self.assertLess(np.linalg.norm(offsets, axis=1).max(), .0005)

    def test_singular_wrist_does_not_translate_instead_of_turning(self):
        for axis in (4, 5, 6):
            st, q = self.robot(axis), HOME.copy()
            q[4] = 0.
            for i in range(5):
                np.testing.assert_allclose(self.step(st, q, i), 0., atol=1e-10)
            self.assertTrue(st.cartesian_jog.blocked)
            self.assertEqual(st.cartesian_jog.forecast.constraint, '奇异方向受限')

    def test_camera_j4_relief_preserves_path_and_orientation_budget(self):
        distance = {}
        for policy in ('strict', 'tool_axis', 'position'):
            st, q = self.robot(2, policy), J4_POSE.copy()
            path = [q.copy()]
            for i in range(110):
                self.step(st, q, i)
                path.append(q.copy())
            samples = np.array(path)
            self.assertGreaterEqual((self.model.upper-samples).min(), self.config['joint_margin']-1e-9)
            poses = self.model.transforms(samples)
            xyz = poses[:, :3, 3]-poses[0, :3, 3]
            distance[policy] = xyz[-1, 1]
            self.assertLess(np.linalg.norm(xyz[:, [0, 2]], axis=1).max(), .0001)
            relative = poses[0, :3, :3].T @ poses[:, :3, :3]
            quat = Rotation.from_matrix(relative).as_quat()
            roll = 2*np.arctan2(abs(quat[:, 2]), abs(quat[:, 3]))
            tilt = np.arccos(np.clip(relative[:, 2, 2], -1., 1.))
            self.assertLessEqual(max(roll), np.deg2rad(st.gp['roll_budget_deg']))
            limit = np.deg2rad(st.gp['tilt_budget_deg']) if policy == 'position' else st.config['orientation_tolerance']
            self.assertLessEqual(max(tilt), limit)
        self.assertGreater(distance['tool_axis'], distance['strict']+.0001)
        self.assertGreater(distance['position'], distance['tool_axis'])

    def test_release_and_repress_preserve_reference_and_budget(self):
        st, q = self.robot(2, 'tool_axis'), J4_POSE.copy()
        for i in range(15):
            self.step(st, q, i)
        initial = st.assist_anchor.copy()
        st._publish_zero()
        np.testing.assert_array_equal(st.last_jog, np.zeros(6))
        self.step(st, q, 16)
        np.testing.assert_array_equal(st.assist_anchor, initial)
        # A drift outside the roll budget must not get re-anchored on release.
        st._publish_zero()
        st.assist_anchor = self.model.transforms(q)[0, :3, :3] @ Rotation.from_euler('z', 6., degrees=True).as_matrix()
        for i in range(17, 20):
            np.testing.assert_allclose(self.step(st, q, i), 0., atol=1e-10)
        self.assertEqual(st.cartesian_jog.planner.info['fallback'], '姿态辅助余量不足')

    def test_j4_to_j6_boundary_allows_inward_motion(self):
        st = self.robot(2)
        for idx in (3, 4, 5):
            for sign in (-1, 1):
                q = HOME.copy()
                q[idx] = (self.model.upper if sign > 0 else self.model.lower)[idx] - sign*self.config['joint_margin']
                st.latched_bound = sign*(idx+1)
                v = np.eye(6)[idx]*sign*.05
                self.assertEqual(st._limit_jog(q, v, 100., coordinated=True)[1], 0.)
                np.testing.assert_allclose(st._limit_jog(q, -v, 100., coordinated=True)[0], -v)

    def test_qp_exceptions_invalid_output_and_timeout_brake(self):
        for failure in ('exception', 'nonfinite', 'timeout'):
            with self.subTest(failure=failure):
                st, q = self.robot(3), HOME.copy()
                self.clock.side_effect = None
                for i in range(10):
                    self.step(st, q, i)
                previous = st.last_jog.copy()
                self.assertGreater(np.max(abs(previous)), .02)
                expected = brake(previous, self.dt*st.config['joint_acceleration'])
                if failure == 'timeout':
                    self.clock.side_effect = [1., 1.+2.*self.dt]
                    v = self.step(st, q, 10)
                    self.assertEqual(st.cartesian_jog.planner.info['fallback'], '求解超时制动')
                else:
                    options = (dict(side_effect=np.linalg.LinAlgError('singular')) if failure == 'exception'
                               else dict(return_value=(np.array([np.nan]), 1)))
                    with patch('scripts.tools.gamepad_control.jog_constraints.constrained_jog', **options) as solver:
                        v = self.step(st, q, 10)
                    self.assertTrue(solver.called)
                    self.assertIn('fallback', st.cartesian_jog.planner.info)
                np.testing.assert_allclose(v, expected, atol=1e-9)
