"""Offline JS homing through the installed v188 SDK. Never open a CAN socket."""
import importlib.util
import math
import struct
import unittest
from unittest.mock import patch

if importlib.util.find_spec('pyAgxArm') is None:
    raise unittest.SkipTest('move_js tests require the project Python environment')

from pyAgxArm.protocols.can_protocol.drivers.piper_l.versions.v188.driver import Driver

from scripts.tools.control_panel import mit_home as home
from tests.test_control_panel_mit_home import Feedback


SPEED = (0x151, bytes.fromhex('01FF0A0000000000'))
MODE = (0x151, bytes.fromhex('01010AAD00000000'))
AXES = (0x155, 0x156, 0x157)


class OfflineJsCodecTests(unittest.TestCase):
    def test_missing_speed_frame_and_ordered_echoes(self):
        from scripts.tools.control_panel.js_home import MoveJS
        from unittest.mock import Mock
        adapter = MoveJS('mock')
        with patch.object(adapter.arm, 'set_speed_percent'), self.assertRaisesRegex(RuntimeError, '速度设置'):
            adapter.encode([0.]*6, home.joint_limits())
        adapter = MoveJS('mock')
        batch = adapter.encode([0.]*6, home.joint_limits())
        adapter.first_sent = 0.
        state = Mock()
        for frame in batch:
            adapter.observe(state, frame, .01, .1)
        with self.assertRaisesRegex(RuntimeError, '冲突'):
            adapter.observe(state, SPEED, .02, .1)

    def test_bad_sdk_groups_are_rejected_before_any_target(self):
        from types import SimpleNamespace
        from scripts.tools.control_panel.js_home import MoveJS

        def frame(key, data):
            return SimpleNamespace(arbitration_id=key, data=data, is_extended_id=False,
                                   is_remote_frame=False, is_error_frame=False, is_fd=False, dlc=8)

        normal = [frame(*MODE)] + [frame(key, bytes(8)) for key in AXES]
        for messages in (normal[1:], normal[:-1], [normal[0], *normal[:0:-1]],
                         [frame(0x151, bytes(8)), *normal[1:]],
                         [*normal[:-1], frame(0x157, bytes.fromhex('0000000000000001'))]):
            with self.subTest(count=len(messages)):
                adapter = MoveJS('mock')
                def inject(target):
                    for message in messages:
                        adapter.context.get_comm().send(message)
                with patch.object(adapter.arm, 'move_js', side_effect=inject), self.assertRaises(RuntimeError):
                    adapter.encode([0.]*6, home.joint_limits())
                self.assertIsNone(adapter.context.get_comm())
