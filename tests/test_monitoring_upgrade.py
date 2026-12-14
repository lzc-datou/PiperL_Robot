"""Offline tests for TCP selection, live status and six-axis dwell. No CAN or ROS."""
from io import StringIO
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from scripts.task.common.schema import load_config
from scripts.task.servo_tracking.core import RobotModel
from scripts.tools.gamepad_control.tcp_profiles import FLANGE_TCP, TcpProfile
from scripts.tools.monitoring.point_panel import PointPanel
from scripts.tools.monitoring.read_joint_angles import JointFeedback, ROOT, main
from scripts.tools.monitoring.tcp_source import TcpFollower, resolve_profile


PROBE = TcpProfile('fixture_probe', (.005, -.004, .2), (3., 5., 7.))
MODULE = 'scripts.tools.monitoring.tcp_source'


class TcpSources(unittest.TestCase):
    def test_configured_default_and_user_profile(self):
        offset = (.01, .02, .03, .1, .2, .3)
        with patch(MODULE + '.load_tcp_profiles', return_value=(PROBE,)):
            np.testing.assert_allclose(resolve_profile(None, offset).model_offset(), offset)
            self.assertEqual(resolve_profile('flange', offset), FLANGE_TCP)
            self.assertEqual(resolve_profile(PROBE.name, offset), PROBE)
            with self.assertRaises(ValueError):
                resolve_profile('unknown', offset)
        with patch(MODULE + '.load_tcp_profiles', return_value=(TcpProfile('flange', PROBE.position_m, PROBE.rpy_deg),)):
            with self.assertRaises(ValueError):
                resolve_profile('flange', offset)

    def test_invalid_cli_never_starts_monitor(self):
        with patch('scripts.tools.monitoring.read_joint_angles.monitor') as run, patch('sys.stderr',StringIO()):
            for args in (['--tcp-profile', ' '], ['--tcp-profile','flange','--follow-gamepad'],
                         ['--follow-gamepad','--fk-source','moveit'], ['--tcp-profile','flange','--tcp','link6'],
                         ['--follow-gamepad','--no-points']):
                with self.subTest(args=args), self.assertRaises(SystemExit):
                    main(args)
            run.assert_not_called()

    def setUp(self):
        ros = Mock()
        modules = {'rclpy':ros, 'rclpy.context':Mock(), 'rclpy.executors':Mock(),
                   'rclpy.signals':Mock(), 'std_msgs.msg':SimpleNamespace(String=str)}
        with patch.dict('sys.modules', modules):
            self.f = TcpFollower('mock_can')
        self.addCleanup(self.f.close)
        self.f.node.create_subscription.assert_called_once_with(str,self.f.topic,self.f.receive,1)
        self.endpoints = self.f.node.get_publishers_info_by_topic
        self.endpoints.return_value = [SimpleNamespace(endpoint_gid=[1])]
        self.assertIsNone(self.f.poll())
        clock = patch(MODULE+'.time')
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.clock.time.return_value = 100.
        self.clock.monotonic.return_value = 3.

    def publish(self, **overrides):
        data = dict(mode='real',can_port='mock_can',published_wall_s=99.95,active_tcp=PROBE.as_dict())
        data.update(overrides)
        self.f.receive(SimpleNamespace(data=json.dumps(data)))
        return self.f.poll()

    def test_only_valid_fresh_status(self):
        for bad in (dict(mode='sim'),dict(can_port='other'),dict(published_wall_s=99.4),
                    dict(published_wall_s=100.5),dict(published_wall_s=float('nan')),
                    dict(active_tcp={'name':'bad'}),dict(active_tcp=dict(PROBE.as_dict(),rpy_deg=[1,2]))):
            with self.subTest(bad=bad):
                self.assertIsNone(self.publish(**bad))
        self.assertEqual(self.publish(), PROBE)
        self.f.receive(SimpleNamespace(data='[]'))
        self.assertIsNone(self.f.poll())
        self.assertIsNone(self.publish(published_wall_s=99.9))

    def test_timeout_clock_reversal_and_duplicate(self):
        self.assertEqual(self.publish(), PROBE)
        self.assertIsNone(self.publish(active_tcp=FLANGE_TCP.as_dict()))
        self.assertEqual(self.publish(published_wall_s=99.97), PROBE)
        self.clock.monotonic.return_value = 3.36
        self.assertIsNone(self.f.poll())
        self.assertEqual(self.publish(published_wall_s=99.98), PROBE)
        self.clock.time.return_value = 100.4
        self.assertIsNone(self.f.poll())
        self.clock.time.return_value = 100.
        self.assertIsNone(self.f.poll())

    def test_discovery_loss_multiple_publishers_and_handover(self):
        self.assertEqual(self.publish(), PROBE)
        self.endpoints.return_value = [SimpleNamespace(endpoint_gid=[2])]
        self.assertIsNone(self.f.poll())
        self.assertEqual(self.publish(), PROBE)
        self.endpoints.return_value.append(SimpleNamespace(endpoint_gid=[3]))
        self.assertIsNone(self.f.poll())
        self.endpoints.return_value.clear()
        self.assertIsNone(self.f.poll())


class FeedbackWindow(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)/'points'
        self.follower = Mock()
        self.follower.poll.return_value = PROBE
        with patch('sys.stdin.isatty',return_value=False), patch(
                'scripts.tools.monitoring.point_panel.TcpFollower',return_value=self.follower):
            self.panel = PointPanel(ROOT, snapshot_dir=self.path, follow_channel='mock_can')
        self.addCleanup(self.panel.close)
        self.feedback = JointFeedback()
        self.feedback.degrees = [3.,20.,-28.,5.,0.,0.]

    def draw(self,t,key='',stamps=None):
        self.panel.keys = lambda:key
        self.feedback.received_at = [t]*6 if stamps is None else stamps
        return self.panel.render(self.feedback,t,.5)

    def test_switch_invalidates_history_and_preserves_frozen_source(self):
        for i in range(7):
            self.draw(i*.05)
        self.follower.poll.return_value = FLANGE_TCP
        self.draw(.32,'s')
        self.assertFalse(self.path.exists())
        for i in range(1,8):
            self.draw(.32+.05*i)
        self.draw(.69,'p')
        self.follower.poll.return_value = PROBE
        self.draw(.7,'s')
        directory, = self.path.iterdir()
        capture = load_config(directory/'pose.yaml')['capture']
        self.assertEqual(capture['tcp_profile'], FLANGE_TCP.as_dict())
        self.assertEqual(capture, load_config(directory/'joint.yaml')['capture'])
        self.assertEqual(capture['tcp_source'], 'gamepad')
        self.assertNotEqual(capture['kinematics_sha256'], self.panel.local_fk.kinematics_sha256)
        self.assertIn(PROBE.name,self.draw(.72,'r'))

    def test_follow_timeout_blocks_new_snapshot_without_defaulting(self):
        for i in range(7):
            self.draw(i*.05)
        self.follower.poll.return_value = None
        self.assertNotIn('position_m:', self.draw(.35,'s'))
        self.assertIsNone(self.panel.frozen)
        self.assertFalse(self.path.exists())
        self.follower.poll.return_value = PROBE
        self.draw(.4,'p')
        self.assertIsNone(self.panel.frozen)

    def test_fk_matches_gamepad_under_nonzero_rotation(self):
        for i in range(7):
            self.draw(i*.05)
        self.draw(.32,'p')
        urdf = ROOT/'piperl_ws/src/agx_arm_ros/src/agx_arm_description/agx_arm_urdf/piper_l/urdf/piper_l_description.urdf'
        model = RobotModel(urdf.read_text(),tip='link6',tip_offset=PROBE.model_offset())
        pose = model.pose(np.deg2rad(self.feedback.degrees))
        point = self.panel.frozen['pose']['points'][0]
        np.testing.assert_allclose(point['position_m']+point['orientation_xyzw'], pose, atol=1e-8)

    def test_duplicates_gap_and_stuck_pair(self):
        for i in range(3):
            self.draw(i*.1)
        self.draw(.39,'p',[.2]*6)
        self.assertIsNone(self.panel.frozen)
        self.draw(.40,'p')
        self.assertIsNone(self.panel.frozen)
        for i in range(9):
            now = .45+.05*i
            self.draw(now,'p',[.4]*2+[now]*4)
        self.assertIsNone(self.panel.frozen)

    def test_short_motion_between_redraws_is_observed(self):
        self.draw(0.)
        for i in range(1,41):
            self.feedback.received_at = [i*.01]*6
            self.feedback.degrees[0] = 3.5 if i==25 else 3.
            self.panel.observe(self.feedback,i*.01,.5)
        self.draw(.41,'p')
        self.assertIsNone(self.panel.frozen)
        for i in range(42,62):
            self.feedback.received_at = [i*.01]*6
            self.panel.observe(self.feedback,i*.01,.5)
        self.draw(.62,'p')
        self.assertIsNotNone(self.panel.frozen)

    def test_two_millisecond_pair_stagger_at_ten_hz_survives_redraw_mid_cycle(self):
        self.draw(0.)
        for i in range(1,5):
            for pair in range(3):
                t = i*.1 + pair*.001
                self.feedback.received_at[2*pair:2*pair+2] = [t,t]
                self.panel.observe(self.feedback,t,.5)
                if not pair:
                    self.draw(t,'p',self.feedback.received_at)
                    self.assertIsNone(self.panel.frozen)
        self.draw(.403,'p',self.feedback.received_at)
        self.assertIsNotNone(self.panel.frozen)

    def test_common_time_must_cover_all_pairs(self):
        for i in range(7):
            t = .05*i
            self.draw(t+.02,'p',[t,t,t+.01,t+.01,t+.02,t+.02])
        self.assertIsNone(self.panel.frozen)
        self.draw(.35,'p',[.33,.33,.34,.34,.35,.35])
        self.assertIsNotNone(self.panel.frozen)


if __name__ == '__main__':
    unittest.main()
