"""The simulation display must not derive the goal from moving feedback or old IK."""
from types import SimpleNamespace
from unittest.mock import Mock

from builtin_interfaces.msg import Time
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from scripts.task.visual_servo.observation import read_pose
from scripts.task.visual_servo.scene import BoardScene, Fixture, demo_offset


def fixture():
    cfg = dict(pattern=[8, 11], size=.015, distance_m=.15, sim_dynamic_board=True)
    initial = np.eye(4)
    initial[:3, :3] = Rotation.from_euler('zy', [.4, .65]).as_matrix()
    initial[:3, 3] = [.35, .06, .34]
    scene = BoardScene(cfg, np.eye(4), initial)
    sim = SimpleNamespace(cfg=cfg, scene=scene, display_active=True, visible=True,
                          locked=200, aruco_ids=[100, 200], slots={(100, 0): 0, (200, 0): 1},
                          target_type='aruco', marker_sizes={200: .07}, marker_size=.06,
                          started=10., sync_start=True, manual=None, motion=None,
                          reference_display=Mock(), last_display_ns=None)
    sim.reference_board = Fixture.reference_board.__get__(sim)
    sim.board_offset = Fixture.board_offset.__get__(sim)
    return sim


def test_latest_board_and_feedback_have_one_stamp_and_independent_motion():
    sim = fixture()
    q = [.1, .2, -.3, .4, .5, .6]
    for sec, joints in [(11, q), (12, [-x for x in q])]:
        stamp = Time(sec=sec, nanosec=250_000_000)
        Fixture.display_reference(sim, stamp, joints)
        frame = sim.reference_display.publish.call_args.args[0]
        assert frame.header.stamp == stamp and frame.header.frame_id == 'base_link'
        assert frame.has_target and frame.distance_m == .15
        np.testing.assert_array_equal(frame.feedback, joints)
        np.testing.assert_allclose(frame.size_m, [.07, .07])
        expected = sim.scene.tool @ demo_offset(sec+.25-10., dynamic=True)
        expected[:3, 3] += .15*sim.scene.tool[:3, 2]+.12*expected[:3, 0]
        np.testing.assert_allclose(read_pose(frame.board), expected, atol=1e-12)
        # Changing the wrist changes camera coordinates but not the board.
        wrist = np.eye(4)
        wrist[:3, 3] = joints[:3]
        projected = wrist @ sim.scene.camera_board(wrist, sim.board_offset(sec+.25))
        projected[:3, 3] += projected[:3, :3] @ (sim.scene.center+[.12, 0., 0.])
        np.testing.assert_allclose(projected, expected, atol=1e-12)


@pytest.mark.parametrize('change', [dict(visible=False), dict(display_active=False), dict(locked=None),
                                    dict(locked=400), dict(aruco_ids=[200, 200]), dict(slots={})])
def test_missing_target_clears_ghost_without_losing_solid(change):
    sim = fixture()
    Fixture.display_reference(sim, Time(sec=11), [0.]*6)
    assert sim.reference_display.publish.call_args.args[0].has_target
    vars(sim).update(change)
    Fixture.display_reference(sim, Time(sec=12), [.1]*6)
    frame = sim.reference_display.publish.call_args.args[0]
    assert not frame.has_target
    np.testing.assert_array_equal(frame.feedback, [.1]*6)


def test_checkerboard_and_manual_motion_follow_camera_geometry():
    sim = fixture()
    sim.target_type, sim.locked = 'chessboard', None
    sim.manual = demo_offset(1.5, dynamic=True)
    board, size = sim.reference_board(sim.board_offset(25.))
    np.testing.assert_allclose(size, [.135, .18])
    np.testing.assert_allclose(board, sim.scene.board_pose(sim.manual))


@pytest.mark.parametrize('renderer,expected', [(b'llvmpipe (LLVM 20)', True), (b'softpipe', True),
                                                (b'Mesa Intel Graphics', False), (b'NVIDIA', False)])
def test_renderer_detection_and_override(renderer, expected, monkeypatch):
    from scripts.task.visual_servo import sim_display

    monkeypatch.delenv('LIBGL_ALWAYS_SOFTWARE', raising=False)
    info = SimpleNamespace(stdout=b'OpenGL renderer string: '+renderer)
    monkeypatch.setattr(sim_display.subprocess, 'run', Mock(return_value=info))
    assert sim_display.software_renderer() is expected
    for value, enabled in [('0', False), ('1', True)]:
        monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', value)
        assert sim_display.software_renderer() is enabled
    assert sim_display.subprocess.run.call_count == 1
