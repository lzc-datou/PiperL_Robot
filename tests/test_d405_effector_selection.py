"""Verify the project effector option and coordinate calibration without running drivers."""
from importlib import import_module, util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from scripts.piperl.deployment import load_driver_config
from scripts.piperl.launch_official import launch_arguments
from scripts.piperl.robot_model import check_planning_effector, has_d405_collisions
from scripts.piperl.simulation_zero import simulated_joints, simulation_joint6_offset
from scripts.task.servo_tracking.core import RobotModel

ROOT = Path(__file__).resolve().parents[1]


class DriverSelectionTests(unittest.TestCase):
    def test_fixed_effector_uses_the_official_passive_driver(self):
        options = ['effector_type:=d405_connector']
        settings = load_driver_config()
        planning = launch_arguments('moveit', settings, options)
        self.assertIn('effector_type:=none', planning)
        self.assertIn('piperl_real_effector_type:=d405_connector', planning)
        driver = launch_arguments('driver', settings, options)
        self.assertIn('effector_type:=none', driver)
        self.assertFalse(any(arg.startswith('piperl_real_effector_type:=') for arg in driver))


class EffectorSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from ament_index_python.packages import get_package_share_path
            from launch import LaunchContext
            share = get_package_share_path('agx_arm_moveit')
        except (ImportError, LookupError) as exc:
            raise unittest.SkipTest('Use the project ROS runtime') from exc
        if not (share / 'launch/_upstream_moveit_config_builder.py').exists():
            raise unittest.SkipTest('Use scripts/piperl/run.sh to expose the project model')
        with patch.object(sys, 'path', [str(share/'launch'), *sys.path]):
            cls.builder = import_module('_moveit_config_builder')
        cls.context = LaunchContext

    def official_model(self, effector, follow, **overrides):
        context = self.context()
        context.launch_configurations.update(arm_type='piper_l', effector_type=effector,
                                             revo2_type='left', follow=follow, tcp_offset='[0,0,0,0,0,0]',
                                             **overrides)
        return self.builder.build_moveit_config(context)

    def test_standalone_moveit_selects_geometry_and_calibration_independently(self):
        offset = simulation_joint6_offset('piper_l')
        target = [0.1, 1.4, -1.2, 0.3, 1.0, 0.6]
        for effector in ('none', 'd405_connector'):
            with self.subTest(effector=effector):
                physical = self.official_model(effector, 'true')
                simulated = self.official_model(effector, 'false')
                actual = physical.robot_description['robot_description']
                virtual = simulated.robot_description['robot_description']
                check_planning_effector(ET.fromstring(virtual), effector)
                self.assertEqual(has_d405_collisions(ET.fromstring(virtual)), effector == 'd405_connector')
                actual_model = RobotModel(actual)
                virtual_model = RobotModel(virtual)
                np.testing.assert_allclose(virtual_model.lower[5] + offset, actual_model.lower[5])
                np.testing.assert_allclose(virtual_model.upper[5] + offset, actual_model.upper[5])
                np.testing.assert_allclose(virtual_model.pose(simulated_joints(target, offset)),
                                           actual_model.pose(target), atol=1e-12)
        physical = self.official_model('none', 'false', piperl_real_effector_type='d405_connector')
        model = ET.fromstring(physical.robot_description['robot_description'])
        self.assertTrue(has_d405_collisions(model))
        self.assertAlmostEqual(RobotModel(physical.robot_description['robot_description']).upper[5], 2.9670597)

    def servo_parameters(self, mode, **overrides):
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters

        path = ROOT/'scripts/task/servo_tracking/task.launch.py'
        spec = util.spec_from_file_location('d405_servo_launch', path)
        module = util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = self.context()
        context.launch_configurations.update(mode=mode, rviz='false',
                                             config=str(path.parent/'config/config.yaml'), **overrides)
        return {node._Node__node_name: evaluate_parameters(context, node._Node__parameters)
                for node in module.build(context) if isinstance(node, Node)}

    def test_d405_support_points_up_at_reported_joint_zero(self):
        virtual = self.official_model('d405_connector', 'false').robot_description['robot_description']
        real_follow = self.official_model('d405_connector', 'true').robot_description['robot_description']
        combined = self.official_model('none', 'true', piperl_real_effector_type='d405_connector')
        bare = self.official_model('none', 'true').robot_description['robot_description']
        descriptions = {
            'official_real_follow': real_follow,
            'official_real_combined': combined.robot_description['robot_description'],
            'official_sim': virtual,
        }
        for mode in ('sim', 'real'):
            nodes = self.servo_parameters(mode, effector_type='d405_connector')
            descriptions[f'servo_{mode}'] = nodes['move_group'][0]['robot_description']
            self.assertEqual(descriptions[f'servo_{mode}'],
                             nodes['robot_state_publisher'][0]['robot_description'])
        zero = np.zeros(6)
        for name, urdf in descriptions.items():
            with self.subTest(launcher=name):
                support = RobotModel(urdf, tip='terminal_connector_link').transforms(zero)[0]
                # The support's CAD long axis is +X. J6 is 5 degrees from horizontal at home.
                np.testing.assert_allclose(support[:3, 0], [-np.sin(np.deg2rad(5)), 0., np.cos(np.deg2rad(5))],
                                           atol=1e-6)
                for link in ('terminal_camera_plate_link', 'd405_housing_link'):
                    model, reference = RobotModel(urdf, tip=link), RobotModel(virtual, tip=link)
                    np.testing.assert_allclose(model.transforms(zero), reference.transforms(zero), atol=1e-9)
                if 'real' in name:
                    q = [0.1, 1.4, -1.2, 0.3, 1.0, 0.6]
                    model, reference = RobotModel(urdf), RobotModel(bare)
                    np.testing.assert_allclose(model.transforms(q), reference.transforms(q), atol=1e-12)
                    np.testing.assert_array_equal(model.lower, reference.lower)
                    np.testing.assert_array_equal(model.upper, reference.upper)

    def test_servo_defaults_to_bare_flange_and_accepts_d405_override(self):
        for mode in ('sim', 'real'):
            with self.subTest(mode=mode):
                bare = self.servo_parameters(mode)
                bare_urdf = ET.fromstring(bare['move_group'][0]['robot_description'])
                check_planning_effector(bare_urdf, 'none')
                self.assertIsNone(bare_urdf.find("link[@name='d405_housing_link']"))
                mounted = self.servo_parameters(mode, effector_type='d405_connector')
                mounted_urdf = ET.fromstring(mounted['move_group'][0]['robot_description'])
                self.assertIsNotNone(mounted_urdf.find("link[@name='d405_housing_link']/visual"))
                self.assertEqual(has_d405_collisions(mounted_urdf), mode == 'sim')
                self.assertEqual(bare_urdf.find("joint[@name='joint6']/origin").attrib,
                                 mounted_urdf.find("joint[@name='joint6']/origin").attrib)

    def test_real_gamepad_keeps_visuals_and_rejects_them_as_a_planning_collision_model(self):
        nodes = self.servo_parameters(
            'real', effector_type='d405_connector',
            gamepad='true', gamepad_input_source='evdev',
            gamepad_mapping_verified='true', gamepad_link_verified='true',
        )
        urdf = ET.fromstring(nodes['move_group'][0]['robot_description'])
        self.assertIsNotNone(urdf.find("link[@name='d405_housing_link']/visual"))
        self.assertIsNone(urdf.find("link[@name='d405_housing_link']/collision"))
        self.assertEqual(nodes['agx_arm_ctrl_single_node'][0]['effector_type'], 'none')
        with self.assertRaisesRegex(RuntimeError, 'd405_connector'):
            check_planning_effector(urdf, 'd405_connector')
