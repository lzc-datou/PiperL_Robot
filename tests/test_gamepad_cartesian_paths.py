"""Direction, precision and persistence regressions for Cartesian teaching."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.core import RobotModel, load_config
from scripts.task.servo_tracking.jog_increment import IncrementSettings, JogIncrement, LINEAR_STEPS, ANGULAR_STEPS
from scripts.task.servo_tracking.cartesian_jog import JogLimits, base_twist, cartesian_step
from scripts.tools.gamepad_control.workframes import WorkFrame, load_workframes, save_workframe
from tests.test_servo_tracking import CONFIG, URDF


class CartesianPathTests(unittest.TestCase):
    def test_base_z_lift_starts_continuously_on_both_sides_of_wrist_zero(self):
        model = RobotModel(URDF.read_text(), tip='link6')
        config = load_config(CONFIG)
        config.update(joint_speed=1.5, joint_acceleration=1.5)
        for j5 in (-.5, -.05, -.001, 0., .001, .05, .5):
            with self.subTest(j5_deg=j5):
                q = np.deg2rad([.105, .196, -.317, -11.249, j5, 11.328])
                pose = model.transforms(q)[0]
                velocity, refused = cartesian_step(model, q, pose, np.eye(6)[2] * .06, np.zeros(6), .01,
                    config, np.zeros(6), JogLimits(), orientation_target=Rotation.from_matrix(pose[:3, :3]))
                displacement = model.transforms(q + .01 * velocity)[0, :3, 3] - pose[:3, 3]
                self.assertFalse(refused)
                self.assertGreater(displacement[2], .00004)
                self.assertLess(np.linalg.norm(displacement[:2]), 1e-7)
                self.assertLess(np.max(np.abs(velocity[[3, 5]])), .001)

    def test_rank_deficient_translation_preserves_direction_and_brakes_before_unavoidable_tilt(self):
        # Only X and Y translate. X is coupled to wrist roll and Z cannot move.
        jacobian = np.diag([.1, .1, 0., 0., 0., 0.])
        jacobian[3, 0] = 1.
        def transforms(joints):
            joints = np.atleast_2d(joints)
            poses = np.tile(np.eye(4), (len(joints), 1, 1))
            poses[:, :3, 3] = joints @ jacobian[:3].T
            poses[:, :3, :3] = Rotation.from_rotvec(joints @ jacobian[3:].T).as_matrix()
            return poses
        model = SimpleNamespace(transforms=transforms, jacobian=lambda q: jacobian)
        config = load_config(CONFIG)
        dt, attitude = .01, Rotation.identity()
        q, previous = np.zeros(6), np.zeros(6)
        forecast = JogLimits()
        def step(axis):
            pose = transforms(q)[0]
            correction = np.r_[np.zeros(3), 6. * (attitude * Rotation.from_matrix(pose[:3, :3]).inv()).as_rotvec()]
            return cartesian_step(model, q, pose, .06 * np.eye(6)[axis], correction, dt, config,
                                  previous, forecast, orientation_target=attitude)
        velocity, refused = step(2)
        self.assertTrue(refused)
        np.testing.assert_array_equal(velocity, np.zeros(6))
        for _ in range(180):
            velocity, _ = step(0)
            self.assertLessEqual(max(abs(velocity - previous)), dt * config['joint_acceleration'] + 1e-9)
            q += dt * velocity
            previous = velocity
            self.assertLessEqual(abs(q[0]), config['orientation_tolerance'] + 1e-10)
        self.assertGreater(q[0], .9 * config['orientation_tolerance'])
        np.testing.assert_array_equal(q[1:], np.zeros(5))

    def test_three_point_right_handed_work_frame_and_atomic_reload(self):
        f = WorkFrame('  工件  ', (1.,2.,3.), (1.,3.,3.), (1.,3.2,4.))
        r = f.rotation()
        np.testing.assert_allclose(r.T @ r, np.eye(3))
        self.assertAlmostEqual(np.linalg.det(r), 1.)
        np.testing.assert_allclose(base_twist([1.,0.,0.,0.,1.,0.], np.eye(3), 'work', r),
                                   [0.,1.,0.,0.,0.,1.])
        with TemporaryDirectory() as directory:
            path = Path(directory)/'workframes.yaml'
            save_workframe(f, path)
            with self.assertRaises(ValueError):
                save_workframe(f, path)
            self.assertEqual(load_workframes(path), (f,))
        for bad in ((1.,2.,3.), (1.,4.,3.), (np.nan, 3., 4.)):
            with self.subTest(point=bad), self.assertRaises(ValueError):
                WorkFrame('bad', f.origin_m, f.x_point_m, bad)

    def test_all_increment_sizes_require_measured_settling_and_a_new_press(self):
        axis = np.array([1.,0.,0.])
        origin = np.eye(4)
        for angular, choices in ((False, LINEAR_STEPS), (True, ANGULAR_STEPS)):
            for length in choices:
                with self.subTest(angular=angular, length=length):
                    settings = IncrementSettings(True, **{'angular_rad' if angular else 'linear_m': length})
                    jog = JogIncrement()
                    index = 3 if angular else 0
                    command = np.eye(6)[index]
                    def sample(t, actual, tail):
                        return jog.limit(settings, index, 1., axis, actual, tail, t, command, .01)
                    self.assertGreater(sample(1., origin, origin)[index], 0.)
                    end = np.eye(4)
                    if angular:
                        end[:3,:3] = Rotation.from_rotvec(length*axis).as_matrix()
                    else:
                        end[:3,3] = length*axis
                    np.testing.assert_array_equal(sample(1.1, origin, end), np.zeros(6))
                    self.assertEqual(jog.status, '步进中')
                    sample(1.2, end, end)
                    sample(1.34, end, end)
                    self.assertEqual(jog.status, '步进完成')
                    np.testing.assert_array_equal(sample(1.6, end, end), np.zeros(6))
                    jog.release()
                    self.assertGreater(sample(1.7, end, end)[index], 0.)
                    jog.release()
                    self.assertEqual(jog.status, '步进已取消')


if __name__ == '__main__':
    unittest.main()
