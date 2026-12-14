"""Mixed jog must not continue yaw alone after admitted translation covers the request."""
from dataclasses import replace
import unittest
from unittest.mock import patch
import numpy as np

from scripts.tools.gamepad_control.jog_constraints import queue_fraction
from scripts.tools.gamepad_control.core import validate_tool_config
from scripts.tools.gamepad_control.settings import load_tool_config
from tests.test_gamepad_backend import backend, RobotModel, load_config, CONFIG, URDF


class QueueTests(unittest.TestCase):
    def test_queue_progress_scales_both_components(self):
        twist = np.array([0.,0.,.1,0.,0.,.15])
        for lead, expected in ((-.1,1.),(.0095,.5),(.011,0.)):
            scaled = queue_fraction(twist, lead, .1, .01)*twist
            np.testing.assert_allclose(scaled, expected*twist, atol=1e-12)

    def test_waiting_then_continuing_without_latching(self):
        st = backend('ACTIVE')
        st.model = RobotModel(URDF.read_text(),tip='link6')
        st.selection.select('cartesian',1)
        st.input = replace(st.input,axes=(0.,0.,-.8,-1.),lb=True)
        st.config = st.velocity_config = load_config(CONFIG)
        q = np.array(st.config['initial_joints'])
        direction = np.linalg.solve(st.model.jacobian(q), np.array([0.,0.,1.,0.,0.,0.]))
        tail = q + .015*direction
        st.queued_motion = (tail,np.zeros(6),100.,100.)
        st._filter_tcp_target = lambda target,now: np.array([0.,0.,.025,0.,0.,.09])
        with patch('time.time',return_value=100.):
            np.testing.assert_array_equal(st._cartesian_velocity(q,100.),np.zeros(6))
            self.assertFalse(st.cartesian_jog.blocked)
            self.assertEqual(st.cartesian_jog.forecast.constraint,'等待已发轨迹')
            np.testing.assert_array_equal(st.cartesian_jog.planner.info['remaining_twist'],np.zeros(6))
            st.queued_motion = None
            v = st._cartesian_velocity(q,100.01)
            twist = st.model.jacobian(q) @ v
            self.assertGreater(twist[2],0.)
            self.assertAlmostEqual(twist[5]/twist[2],.09/.025,delta=.01)

    def test_old_and_invalid_profiles(self):
        old = load_tool_config()
        for name in ('cartesian_policy','tilt_budget_deg','roll_budget_deg','joint_jerk'):
            old.pop(name)
        self.assertEqual(validate_tool_config(old)['cartesian_policy'],'strict')
        for name,value in [('cartesian_policy','loose'),('roll_budget_deg',16),
                           ('tilt_budget_deg',True),('joint_jerk',float('nan'))]:
            with self.assertRaises(ValueError):
                validate_tool_config(dict(old,**{name:value}))
