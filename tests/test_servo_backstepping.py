import unittest
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from scripts.task.servo_tracking.cartesian_control import (
    CartesianController, backstepping_acceleration)


class BacksteppingTests(unittest.TestCase):
    def test_moving_frame_quaternion_derivative_and_energy(self):
        target = Rot.from_rotvec([.2,.7,-.4])
        actual = Rot.from_rotvec([.6,-.1,.3])
        wt, wr = np.array([.3,.1,.2]), np.array([-.1,.7,.2])
        acc = backstepping_acceleration(target, actual, wt, wr, 5., 25.)
        dt = 1e-7
        def energy(t, r, wt_world, wr_world):
            q = (t.inv()*r).as_quat(canonical=True)
            z = r.inv().apply(wr_world)+10*q[:3]-t.inv().apply(wt_world)
            return 1-q[3]+.5*z@z, -5*q[:3]@q[:3]-25*z@z
        start, derivative = energy(target,actual,wt,wr)
        end, _ = energy(Rot.from_rotvec(wt*dt)*target, Rot.from_rotvec(wr*dt)*actual, wt, wr+acc*dt)
        self.assertAlmostEqual((end-start)/dt, derivative, delta=.003)

    def test_directional_tracking_anchor_preserves_unlimited_and_reverse_components(self):
        c = CartesianController(dict(directional_tracking_limit=True))
        c.antiwindup_limited = (True, True)
        c._last_output[:] = [.09, .02, 0., .1, .2, .3]
        requested = np.array([.12, .01, 0., .1, .2, .3])
        effective = requested.copy()
        effective[0] = .04
        feedback = dict(requested=requested, effective=effective)
        np.testing.assert_allclose(c._tracking_anchor(0, np.zeros(3), feedback), [.04,.02,0.])
        np.testing.assert_allclose(c._tracking_anchor(1, np.zeros(3), feedback), [.1,.2,.3])
        c._last_output[0] = -.05
        np.testing.assert_allclose(c._tracking_anchor(0, np.zeros(3), feedback), [-.05,.02,0.])

    def test_release_clears_target_acceleration(self):
        cfg = dict(attitude_backstepping=True, attitude_lookahead_s=.1, target_lead_s=.05,
                   target_acceleration_gain=.8)
        c = CartesianController(cfg)
        origin = np.r_[np.zeros(3),Rot.identity().as_quat()]
        for i in range(4):
            t = .03*i
            target = np.r_[[t*t,0,0],Rot.from_rotvec([0,t*t,0]).as_quat()]
            c.update(target,origin,t,t,.5,actual_time=t)
        self.assertGreater(np.linalg.norm(c._target_acceleration), 0.)
        c.update(target,origin,.1,.09,.5,actual_time=.1,feedforward_active=False)
        np.testing.assert_array_equal(c._target_acceleration, np.zeros(6))

    def test_sign_invariance_and_base_frame_rotation(self):
        rot = Rot.from_rotvec([.3,.7,-.2])
        target = Rot.from_euler('z',179,degrees=True)
        actual = Rot.from_euler('z',-179,degrees=True)
        w = np.array([.1,.2,.3])
        a = backstepping_acceleration(target, actual, w, w, 5., 25.)
        b = backstepping_acceleration(rot*Rot.from_quat(-target.as_quat()),rot*actual,
                                      rot.apply(w), rot.apply(w), 5., 25.)
        np.testing.assert_allclose(b,rot.apply(a),atol=1e-12)
        self.assertLess(a[2],0)
        self.assertLess(np.linalg.norm(a),6)

    def test_restart_clears_angular_velocity(self):
        c = CartesianController(dict(attitude_backstepping=True))
        actual = np.r_[np.zeros(3),Rot.identity().as_quat()]
        target = np.r_[np.zeros(3),Rot.from_euler('y',.1).as_quat()]
        for stamp in (0.,.01):
            cmd = c.update(target,actual,stamp,0.,.5,actual_time=stamp)
        self.assertGreater(cmd[4],0)
        np.testing.assert_array_equal(c.update(target,actual,1.,0.,.5,actual_time=1.),np.zeros(6))
