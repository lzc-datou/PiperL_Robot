"""Position-grid dynamics and full-window acceptance. No hardware or ROS nodes."""
import numpy as np
import pytest

from scripts.task.visual_servo.ideal_movej import DT, UNIT, PositionSteps
from scripts.task.visual_servo.sim_trajectory import load
from tests.visual_movej_ideal import SUBSTEPS, run, score


def test_position_steps_reversal_from_rest():
    cfg = dict(joint_speed=3., joint_acceleration=12., control=dict(joint_jerk_limit=180.))
    steps = PositionSteps(cfg)
    commands = [steps.advance(np.full(6, v)) for v in np.repeat([1., -.5, 0.], 80)]
    np.testing.assert_allclose(np.rint(commands/UNIT), commands/UNIT)
    speed = np.array(commands)/DT
    acc = np.diff(speed, axis=0, prepend=np.zeros((1, 6)))/DT
    jerk = np.diff(acc, axis=0, prepend=np.zeros((1, 6)))/DT
    assert speed.min() < -.4 and speed.max() > .9
    assert abs(speed).max() <= 3. and abs(acc).max() <= 12. and abs(jerk).max() <= 180.
    cfg['control']['joint_jerk_limit'] = 10.
    with pytest.raises(ValueError):
        PositionSteps(cfg)


def test_scores_both_sides_interior_and_sample_gaps():
    profile = load()['profiles']['combined']
    pre, held = np.zeros((3, 2)), np.zeros((3, SUBSTEPS+1, 2))

    def passes():
        return score(pre, held, profile, 1., .15)['meets_goal']

    assert passes()
    for sample in (pre[0], held[0, 0], held[1, 4], held[-1, -1]):
        for error in ([1., 0.], [0., 2.]):
            sample[:] = error
            assert not passes()
        sample[:] = 0.
    held[1, 1, 0] = .999
    assert not passes()
    held[1, 1, 0] = np.nan
    with pytest.raises(ValueError):
        passes()


def test_combined_ideal_from_rest(tmp_path):
    result = run(tmp_path, cycles=1)
    assert result['hz'] == 200 and result['delay_s'] == 0. and result['meets_goal']
    with np.load(tmp_path/'trace.npz') as trace:
        ticks = result['ticks']
        assert result['meets_5ms'] is None
        assert result['pacing'] == 'unpaced' and 'response_ms' not in trace
        assert trace['cycle_ms'].shape == (ticks,)
        assert np.all(trace['cycle_ms'] >= trace['scene_ms']+trace['control_ms']+trace['validation_ms'])
        assert result['timing']['cycle']['over_5ms'] == int((trace['cycle_ms'] > 5.).sum())
        np.testing.assert_allclose(trace['times_s'], np.arange(ticks)*.005)
        assert trace['joints_rad'].shape == (ticks+1, 6)
        assert trace['held_mm_deg'].shape == (ticks, SUBSTEPS+1, 2)
        np.testing.assert_allclose(trace['before_mm_deg'][1:], trace['held_mm_deg'][:-1, -1], atol=1e-8)



def test_rviz_uses_paired_visual_servo_display():
    from scripts.task.visual_servo.movej_viewer import rviz_config
    config = rviz_config()
    assert config['Panels'][0]['Class'] == 'piper_servo_tracking/Panel'
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'base_link'
    displays = [item['Class'] for item in manager['Displays'][0]['Displays']]
    assert displays.count('piper_servo_tracking/SimTrackingDisplay') == 1
    assert not any(d.endswith(('/RobotModel', '/TargetGhostDisplay', '/InteractiveMarkers')) for d in displays)


def test_rviz_target_uses_same_stamp_and_board_normal():
    from builtin_interfaces.msg import Time
    from scripts.task.visual_servo.geometry import matrix
    from scripts.task.visual_servo.movej_viewer import tracking_frame
    from scripts.task.visual_servo.sim_trajectory import offset_at
    stamp = Time(sec=7, nanosec=5000000)
    q = np.array([0., 1.4, -1.2, .3, 1., 0.])
    board = offset_at(1.3, load()['profiles']['combined'])
    frame = tracking_frame(stamp, q, board, .15)
    assert frame.header.stamp == stamp and frame.header.frame_id == 'base_link'
    assert frame.has_target and frame.reference == frame.BOARD
    np.testing.assert_array_equal(frame.feedback, q)
    p, r = frame.board.position, frame.board.orientation
    displayed = matrix([p.x, p.y, p.z, r.x, r.y, r.z, r.w])
    np.testing.assert_allclose(displayed, board)
    np.testing.assert_allclose(displayed[:3, 3]-frame.distance_m*displayed[:3, 2],
                               board[:3, 3]-.15*board[:3, 2])


def test_timing_distinguishes_cpu_wakeup_and_contiguous_misses(monkeypatch):
    from scripts.task.common.servo import timing
    assert timing.stats([6., 5., 6., 7., 1., 5., 7.])['longest_overrun'] == 2
    assert timing.stats([5., 1.])['over_5ms'] == 0
    clock = timing.CycleTiming()
    monkeypatch.setattr(timing.time, 'monotonic', iter([1.002, 1.006]).__next__)
    clock.start(1.)
    clock.finish()
    summary = clock.summary()
    assert summary['cycle']['over_5ms'] == 0
    assert summary['response']['over_5ms'] == 1
    assert summary['wake']['ms_p50_p99_max'][0] == pytest.approx(2.)
