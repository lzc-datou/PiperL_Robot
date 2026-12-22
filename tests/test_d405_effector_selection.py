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
        arm = RobotModel(physical.robot_description['robot_description'])
        from pyAgxArm.api.constants import ROBOT_JOINT_LIMIT_PRESET_RAD
        sdk = ROBOT_JOINT_LIMIT_PRESET_RAD['piper_l']
        actual = np.column_stack((arm.lower, arm.upper))
        np.testing.assert_allclose(actual, [sdk[f'joint{i}'] for i in range(1, 7)])
        np.testing.assert_allclose(np.rad2deg(actual), [
            [-155.377, 154.856], [-3.066, 194.423], [-173.496, 2.771],
            [-127.229, 128.670], [-89.886, 89.802], [-180., 180.]])

    def servo_parameters(self, mode, **overrides):
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters

        path = ROOT/'scripts/task/servo_tracking/task.launch.py'
        spec = util.spec_from_file_location('d405_servo_launch', path)
        module = util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = self.context()
        context.launch_configurations.update(mode=mode, rviz=overrides.pop('rviz', 'false'),
                                             config=overrides.pop('config', str(path.parent/'config/config.yaml')), **overrides)
        return {node._Node__node_name: evaluate_parameters(context, node._Node__parameters)
                for node in module.build(context) if isinstance(node, Node)}

    def test_predictive_vision_real_graph_without_starting_nodes(self):
        import tempfile
        import yaml
        from scripts.task.servo_tracking.clearance import ConnectorProbe
        from scripts.task.servo_tracking.core import load_config
        from scripts.task.visual_servo import run
        from scripts.task.servo_tracking import run as stack

        vision = ROOT/'scripts/task/visual_servo/config/combined_follow.yaml'
        tools = ROOT/'scripts/tools'
        handeye = tools/'handeye_calibration/results/20261206_210625_540379'
        tcp = tools/'tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml'
        if not (tcp.is_file() and (handeye/'session.json').is_file()):
            self.skipTest('requires the local D405 calibration pair')
        argv = ['run.py', '--mode', 'real', '--velocity-servo', '--predictive',
                '--config', str(vision), '--record-trial', '--effector-type', 'd405_connector',
                '--tcp-file', str(tcp), '--handeye-dir', str(handeye)]
        # Capture the stack arguments before process locks, ROS init or driver creation.
        with patch.object(sys, 'argv', argv), patch.object(run, 'load_camera_messages'), \
                patch.object(stack, 'main') as launch, \
                patch('scripts.task.visual_servo.clock_health.preflight') as clock:
            # Graph construction must never depend on this host's live clock.
            # Verify the negative path first, with all ROS entry points mocked.
            clock.side_effect = ValueError('系统时间跳变')
            with self.assertRaises(SystemExit):
                run.main()
            launch.assert_not_called()
            clock.side_effect = None
            clock.return_value = ''
            run.main()
            self.assertEqual(clock.call_count, 2)
        args = launch.call_args.args[0]
        visual = launch.call_args.kwargs['visual']
        self.assertIn('--predictive', args)
        import argparse
        config = load_config(args[args.index('--config')+1], args[args.index('--control-config')+1])
        parsed = argparse.Namespace(mode='real', predictive=True, no_rviz=False, effector_type='d405_connector')
        stack.configure_tracking(argparse.ArgumentParser(), parsed, config, visual)
        control = config['control']
        with tempfile.TemporaryDirectory(dir=ROOT/'outputs') as temp:
            path = Path(temp)/'control.yaml'
            path.write_text(yaml.safe_dump(control))
            params = dict(visual, visual_log_dir=temp, visual_predictive='true', rviz='true',
                          effector_type='d405_connector', control_config=str(path))
            nodes = self.servo_parameters('real', **params)
            backend = {k: v for group in nodes['servo_backend'] for k, v in group.items()}
            guard = {k: v for group in nodes['servo_guard'] for k, v in group.items()}
            self.assertEqual(backend['work_tcp_file'], str(tcp))
            driver = nodes['agx_arm_ctrl_single_node'][0]
            self.assertFalse(driver['auto_enable'] or driver['control_enabled'])
            np.testing.assert_allclose(driver['tcp_offset'][:3], yaml.safe_load(tcp.read_text())['position_m'])
            np.testing.assert_allclose(driver['mit_kp'], control['mit_kp'])
            self.assertTrue(guard['visual_mode'])
            self.assertNotIn('robot_description_semantic', guard)
            urdf = backend['robot_description']
            self.assertTrue(has_d405_collisions(ET.fromstring(urdf)))
            self.assertEqual(guard['robot_description'], urdf)
            probe = ConnectorProbe(urdf, backend['robot_description_semantic'])
            self.assertTrue(np.isfinite(probe.sample(np.zeros(6)).distance))
            for invalid in ({'rviz': 'false'}, {'effector_type': 'none'}, {'visual_predictive': 'false'}):
                with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                    self.servo_parameters('real', **(params | invalid))

    def test_predictive_vision_rejects_missing_inputs_before_camera_load(self):
        from scripts.task.visual_servo import run
        from scripts.task.servo_tracking import run as stack
        argv = ['run.py', '--mode', 'real', '--predictive']
        with patch.object(run, 'load_camera_messages') as camera, patch.object(stack, 'main') as launch:
            for flags in ([], ['--velocity-servo'], ['--velocity-servo', '--trial-trajectory', 'low'],
                          ['--velocity-servo', '--effector-type', 'd405_connector']):
                with patch.object(sys, 'argv', argv+flags), self.assertRaises(SystemExit):
                    run.main()
        launch.assert_not_called()
        camera.assert_not_called()

    def test_servo_driver_mount_matches_front_aperture(self):
        import tempfile
        import yaml
        from scripts.piperl.robot_model import d405_front_tcp

        folder = ROOT/'config/terminal_connector/meshes'
        triangles = np.fromfile(folder/'connector.stl', dtype='3f4,(3,3)f4,u2', offset=84)
        vertices = triangles['f1'].reshape(-1, 3)
        rim = vertices[vertices[:, 1] == vertices[:, 1].max()]
        centre = .5*(rim.min(axis=0)+rim.max(axis=0))
        np.testing.assert_allclose(centre, [0., 82., -60.], atol=1e-4)
        cfg = yaml.safe_load((ROOT/'scripts/task/servo_tracking/config/config.yaml').read_text())
        cfg.update(simulation_joint_coordinates='driver', tcp_offset=d405_front_tcp())
        with tempfile.NamedTemporaryFile('w', suffix='.yaml') as tmp:
            yaml.safe_dump(cfg, tmp)
            tmp.flush()
            nodes = self.servo_parameters('sim', effector_type='d405_connector', config=tmp.name)
        urdf = nodes['move_group'][0]['robot_description']
        mount = RobotModel(urdf, tip='terminal_connector_link')
        tcp = RobotModel(urdf)
        self.assertGreater(mount.transforms(np.zeros(6))[0][2, 0], .996)
        for q in (np.zeros(6), np.array(cfg['initial_joints']), np.array([.3, 1.3, -.8, -.5, .8, .6])):
            hole = mount.transforms(q)[0] @ np.r_[centre*.001, 1.]
            np.testing.assert_allclose(hole[:3], tcp.pose(q)[:3], atol=1e-7)

    def test_visual_sim_uses_the_same_d405_aperture_and_driver_zero(self):
        import tempfile
        import yaml
        from scripts.piperl.robot_model import d405_front_tcp

        cfg = yaml.safe_load((ROOT/'scripts/task/servo_tracking/config/config.yaml').read_text())
        cfg.update(simulation_joint_coordinates='driver', tcp_offset=d405_front_tcp())
        with tempfile.TemporaryDirectory(dir=ROOT/'outputs') as temp:
            path = Path(temp)/'standalone.yaml'
            path.write_text(yaml.safe_dump(cfg))
            standalone = self.servo_parameters('sim', effector_type='d405_connector', config=str(path))
            visual = self.servo_parameters('sim', effector_type='d405_connector', sim_input='image',
                visual_config=str(ROOT/'scripts/task/visual_servo/config/combined_follow.yaml'),
                visual_log_dir=temp, visual_record_trial='true')
        reference = standalone['move_group'][0]['robot_description']
        urdf = visual['move_group'][0]['robot_description']
        for node in ('servo_guard', 'servo_backend', 'robot_state_publisher', 'sim_board'):
            self.assertEqual(visual[node][0]['robot_description'], urdf)
        self.assertNotIn('agx_arm_ctrl_single_node', visual)
        scene = {k: v for params in visual['sim_board'] for k, v in params.items()}
        np.testing.assert_allclose(scene['work_tcp_offset'], [0., -.060, .082, 0., 0., 0.], atol=1e-12)
        np.testing.assert_allclose(scene['board_reference_joints'], cfg['initial_joints'])
        from scripts.task.visual_servo.geometry import calibration
        ec, _, source = calibration({}, '/nonexistent', sim=True, urdf=urdf)
        self.assertEqual(source['source'], 'urdf_d405_front_face')
        pose = np.asarray(cfg['initial_joints'])
        tcp = RobotModel(urdf).transforms(pose)[0]
        housing = RobotModel(urdf, tip='d405_housing_link').transforms(pose)[0]
        face = np.eye(4)
        face[2, 3] = .023
        np.testing.assert_allclose(tcp @ ec, housing @ face, atol=1e-10)
        for tip in ('tcp_link', 'terminal_connector_link', 'd405_housing_link', 'link6'):
            models = [RobotModel(xml, tip=tip) for xml in (reference, urdf)]
            q = np.array([np.zeros(6), cfg['initial_joints'], [.1, 1.4, -.9, .37, .59, -.8]])
            np.testing.assert_allclose(models[0].transforms(q), models[1].transforms(q), atol=1e-10)
            np.testing.assert_allclose(models[0].lower, models[1].lower)
            np.testing.assert_allclose(models[0].upper, models[1].upper)

    def test_collision_probe_reproduces_both_dec12_servo4_stops(self):
        from scripts.task.servo_tracking.clearance import ConnectorProbe
        cfg = self.official_model('none', 'false', piperl_real_effector_type='d405_connector')
        probe = ConnectorProbe(cfg.robot_description['robot_description'],
                               cfg.robot_description_semantic['robot_description_semantic'])
        for joints, expected_mm in [
                ([1.822002, 1.604756, -1.669244, -.532441, 1.515336, 1.894266], 9.417),
                ([.945401, 1.795210, -1.081707, -1.463631, 1.517411, 2.192623], 9.972)]:
            q = np.asarray(joints)
            contact = probe.sample(q)
            self.assertAlmostEqual(contact.distance*1000., expected_mm, delta=.02)
            np.testing.assert_equal(contact.gradient[:3], 0.)
            self.assertLess(contact.gradient[4], -.04)
            q[4] -= np.deg2rad(1.)
            self.assertGreater(probe.sample(q).distance, .010)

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
