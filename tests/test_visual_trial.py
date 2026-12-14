import json
from types import SimpleNamespace

import numpy as np
import pytest

from scripts.task.servo_tracking.trial_trajectory import offset
from scripts.task.visual_servo.trial_report import report
from scripts.task.visual_servo.trial_backend import TrajectoryBackend


def test_source_only_advances_after_guard_opens():
    received = []
    measured = np.eye(4)
    trial = SimpleNamespace(active=True, source_ok=True, inputs=SimpleNamespace(feedback=[(10., measured)]),
        last_sample=0., start_after=0., check_previous_observation=lambda: None, visual={'max_feedback_gap_s':.05,
        'distance_m':.15}, geometry=SimpleNamespace(ec=np.eye(4)), guard_state='prepared', started=None,
        trace=None, duration=24., profile='low', axis='y', origin=None, clock_s=lambda:trial.inputs.feedback[-1][0],
        accept_observation=lambda *args:received.append(args[-1]), log=SimpleNamespace(write=lambda _:None))
    TrajectoryBackend.sample(trial)
    assert trial.started is None and received[-1].pose[1] == 0.
    trial.guard_state = 'running'
    trial.inputs.feedback.append((11., measured))
    TrajectoryBackend.sample(trial)
    trial.inputs.feedback.append((12., measured))
    TrajectoryBackend.sample(trial)
    assert received[-1].pose[1] == pytest.approx(.03)
    trial.active = False
    TrajectoryBackend.sample(trial)
    assert len(received) == 3


def test_complete_cycles_and_joint_exclusion(tmp_path):
    (tmp_path/'configuration.json').write_text(json.dumps(dict(input_source='deterministic',mode='sim')))
    (tmp_path/'tracking.jsonl').write_text(json.dumps(dict(event='trial_start',stamp=10.,
        profile='medium',axis='y',origin=[0.]*3)))
    (tmp_path/'execution_endpoint.jsonl').write_text('')
    ticks = []
    for i in range(1201):
        t = i/100
        actual = [0., offset('medium',t-.12),0.]
        ticks.append(dict(command_stamp=t+10., feedback_stamp=t+10., feedback_tcp_pose=actual,
            guard_visual_mode=True, active=True, guard='running', frozen=False, waiting=False, boundary='',
            view_limited=False, workspace_scale=1., joint_bound_scale=.5 if i==450 else 1.,
            joint_constraint_scale=1., jog_rad_s=[0.]*6))
    (tmp_path/'control_ticks.jsonl').write_text('\n'.join(map(json.dumps,ticks)))
    result = report(tmp_path)
    assert not result['has_five_scored_cycles'] and result['path_trace_candidate'] is None
    assert result['cycles'][1]['status']=='joint_constrained'
    assert result['cycles'][0]['lag_ms'] == pytest.approx(120., abs=.01)


def test_freehand_comparison_requires_same_input_and_valid_path(tmp_path):
    from scripts.task.servo_tracking.trial_trajectory import FreehandTrace
    from scripts.task.visual_servo.freehand_report import compare, score

    origin = [0.,0.,0.,0.,0.,0.,1.]
    ts = np.arange(0,42.01,.02)
    y = .1*np.sin(np.pi*ts)
    def write(name, rows):
        (tmp_path/name).write_text('\n'.join(map(json.dumps,rows)))
    write('tracking.jsonl', [dict(event='tracking_sample', generation=0,target_id=400,
          stamp=t+100.,target_m=[0.,v,0.]) for t,v in zip(ts,y)])
    trace = FreehandTrace(tmp_path)
    np.testing.assert_allclose(trace.offset(ts),y,atol=1e-10)
    write('tracking.jsonl', [dict(event='trial_start',stamp=100.,origin=origin),
          dict(event='trial_end',stamp=142.)])
    write('execution_endpoint.jsonl', [])
    cfg = dict(mode='sim',guard_visual_mode=True,source_sha256=trace.digest,profile='freehand150',
               control=dict(linear_speed=.3),speed_scale=.5,zero_feedforward=False,effective_braking_delay_s=.16)
    (tmp_path/'configuration.json').write_text(json.dumps(cfg))
    ticks = [dict(active=True,guard_visual_mode=True,guard='running',pbvs=dict(speed_cap_mps=.15),
        boundary='',waiting=False,frozen=False,joint_brake_reason='',view_limited=False,workspace_scale=1.,
        joint_bound_scale=1.,joint_constraint_scale=1.,feedback_stamp=t+100.,command_stamp=t+100.,
        feedback_tcp_pose=[0.,v,0.],jog_rad_s=[0.]*6) for t,v in zip(ts,y)]
    write('control_ticks.jsonl',ticks)
    result = score(tmp_path,trace,'freehand150')
    assert result['qualified'] and result['fast_y_error_p95_mm'] < 1e-7
    assert result['turns'] > 0 and result['worst_turn_overshoot_mm'] < 1e-7
    assert compare(result,result)['status'] == 'inconclusive'
    baseline = dict(result,path_trace=True,fast_y_error_p95_mm=20.)
    assert compare(baseline,dict(baseline,fast_y_error_p95_mm=15.))['status']=='candidate'
    assert compare(baseline,dict(baseline,source_sha256='other'))['status']=='inconclusive'
    ticks[750]['joint_constraint_scale'] = .8
    write('control_ticks.jsonl',ticks)
    assert not score(tmp_path,trace,'freehand150')['qualified']


def test_combined_observation_score_uses_raw_normal_and_exposure_tcp(tmp_path):
    from scripts.task.visual_servo.combined_report import score
    cfg = dict(visual=dict(tracking_mode='normal_align', distance_m=.15))
    (tmp_path/'configuration.json').write_text(json.dumps(cfg))
    (tmp_path/'control_ticks.jsonl').write_text('')
    frame = dict(event='trial_observation', active=True, stamp=1., raw_normal=[0., 0., 1.],
                 raw_center_m=[.01, 0., .15], tcp_pose=[0., 0., 0., 0., 0., 0., 1.],
                 geometry_target_m=[.5, .5, .5])
    (tmp_path/'tracking.jsonl').write_text(json.dumps(frame)+'\n'+json.dumps(dict(frame, stamp=2., raw_normal=None)))
    result = score(tmp_path)
    assert result['observations'] == 2 and result['valid_normals'] == 1
    assert result['position_max_mm'] == pytest.approx(10.) and result['normal_max_deg'] == 0.


def test_two_bad_normals_preserve_center_motion_and_confirm_new_face():
    from scripts.task.visual_servo.geometry import (CameraTarget, DepthTargetGeometry, settings, DEFAULT)
    cfg = settings(DEFAULT.with_name('combined_follow.yaml'))
    cfg.update(workpoint_feedforward=True)  # Exercise the optional workpoint estimator.
    geometry = DepthTargetGeometry(cfg, np.eye(4))
    straight = np.array([0., 0., 1.])
    tilted = np.array([.8, 0., .6])
    for i, normal in enumerate([straight]*10+[tilted, tilted, straight]+[tilted]*5):
        raw, goal = geometry.measure_pair(np.eye(4), CameraTarget([i*.002, 0., .3], normal), 1+i/30)
        if i in (10, 11):
            assert np.array_equal(raw.normal, tilted)
            assert np.allclose(goal.normal, straight)
            assert goal.workpoint_velocity[0] > .02
            assert np.linalg.norm(goal.angular_velocity) < 1e-6
    assert np.allclose(goal.normal, tilted)


def test_center_estimator_tracks_slow_motion_and_resets_across_gaps():
    from scripts.task.visual_servo.geometry import DEFAULT, settings
    from scripts.task.visual_servo.observation import AlphaBetaCenter
    estimator = AlphaBetaCenter(settings(DEFAULT))
    for i in range(90):
        center = np.array([.021*i/30, 0., .2])
        velocity = estimator.update(1+i/30, center)
    assert .014 < velocity[0] < .022
    for i in range(30):
        velocity = estimator.update(4+i/30, center)
    assert not velocity.any()
    assert not estimator.update(6., center+.1).any()


def test_missing_direction_preserves_offset_while_center_still_tracks():
    from scripts.task.visual_servo.geometry import DEFAULT, Goal, TargetContinuity, settings
    from dataclasses import replace
    cfg = settings(DEFAULT)
    stream = TargetContinuity(cfg)
    direction = np.array([.2, 0., np.sqrt(.96)])
    center = np.array([0., 0., .3])
    pose = np.r_[center-cfg['distance_m']*direction, 0., 0., 0., 1.]
    first = Goal(pose, center, center, direction, None, False, False, None)
    stream.update(first, 1.)
    missing = replace(first, normal=None, center=center+[.003, 0., 0.])
    held = stream.update(missing, 1.03)
    np.testing.assert_allclose(held.center-held.pose[:3], center-pose[:3])
    assert held.center[0] > 0 and held.normal is None
    expired = stream.update(missing, 1.25)
    assert (expired.center-expired.pose[:3])[0] < (held.center-held.pose[:3])[0]
