"""Replay-like checks without ROS, camera or joint outputs."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from scripts.task.visual_servo.backend import VisualBackend
from scripts.task.visual_servo.geometry import Goal, StillBoard
from scripts.task.visual_servo.progress import FrozenProgress


CFG = dict(stationary_position_m=.004, stationary_angle_deg=1.2, max_age_s=.22,
           frozen_progress_window_s=1.5)
POSE = np.array([.45, 0., .1, 0., 0., 0., 1.])
BOARD = Goal(POSE, np.array([.45, 0., .25]), np.zeros(3), np.array([0., 0., 1.]),
             0., True, False, 1.)


def locked():
    gate = StillBoard(CFG)
    for i in range(30):
        d = (-1)**i
        raw = replace(BOARD, center=BOARD.center+[d*.001, 0., 0.],
                      normal=np.array([d*.05, 0., np.sqrt(1-.05**2)]))
        live = replace(BOARD, pose=POSE+[d*.0005, 0., 0., 0., 0., 0., 0.], corners=np.full((4, 3), i))
        out = gate.update(i/30, raw, live)
        if i >= 12:
            assert out.pose is gate.anchor.pose
            assert out.corners is live.corners
    return gate


def test_still_release_on_move_tilt_gap_or_loss():
    for stamp, raw in [(1., replace(BOARD, center=BOARD.center+[.009, 0., 0.])),
                       (1., replace(BOARD, normal=np.array([.03, 0., .99955]))),
                       (1.3, BOARD), (1., replace(BOARD, normal=None)), (1., replace(BOARD, switched=True))]:
        gate = locked()
        assert gate.update(stamp, raw, raw) is raw
        assert gate.anchor is None


def test_slow_departure_accumulates_from_original_lock():
    gate = locked()
    for i in range(1, 24):
        moving = replace(BOARD, center=BOARD.center+[i*.0002, 0., 0.])
        gate.update(1.+i/30, moving, moving)
        if gate.anchor is None:
            break
    assert i <= 18


def test_continuous_translation_does_not_lock():
    gate = StillBoard(CFG)
    for i in range(60):
        goal = replace(BOARD, center=BOARD.center+[i*.001, 0., 0.])
        assert gate.update(i/30, goal, goal) is goal
        assert gate.anchor is None


def test_stall_requires_persistent_near_limit_and_no_measured_progress():
    b = SimpleNamespace(wrist_progress=FrozenProgress(CFG), goal=BOARD, visual=CFG,
                        config=dict(hold_position_tolerance=.003, hold_orientation_tolerance=.02),
                        fresh=lambda: True, approval_fresh=lambda: True, frozen_revision=None,
                        feedback=SimpleNamespace(stamp=0.),
                        model=SimpleNamespace(lower=-np.ones(6), upper=np.ones(6)))
    q = np.array([0., 0., 0., -.9, .1, .9])
    for i in range(35):
        b.feedback.stamp = .1*i
        angle = .5-.01*min(i, 17)
        actual = np.r_[POSE[:3], np.sin(angle/2), 0., 0., np.cos(angle/2)]
        stalled = VisualBackend.wrist_stalled(b, q, actual)
        if i <= 17:
            assert not stalled
    assert stalled and 'J4' in b.wrist_detail and 'J6' in b.wrist_detail
    assert not VisualBackend.wrist_stalled(b, np.zeros(6), actual)
    assert not VisualBackend.wrist_stalled(b, q, actual)


def test_wrist_recovery_requires_task_motion_not_free_roll():
    b = SimpleNamespace(visual=CFG, wrist_hold_pose=POSE)
    rolled = np.r_[POSE[:3], 0., 0., np.sin(.1), np.cos(.1)]
    assert not VisualBackend.wrist_goal_changed(b, rolled)
    rolled[0] += .005
    assert VisualBackend.wrist_goal_changed(b, rolled)
    tilted = np.r_[POSE[:3], 0., np.sin(.02), 0., np.cos(.02)]
    assert VisualBackend.wrist_goal_changed(b, tilted)
