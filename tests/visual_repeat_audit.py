"""Check motion, first 0.75 s of final hold, and repeatability from simulation logs."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.visual_servo.trial_report import read_rows
from tests.visual_acceptance import peak_roll


def timing(path, start, end):
    """One timing sample per approved revision that produced a nonzero jog."""
    if not path.exists():
        return {}
    samples = []
    for r in read_rows(path):
        if r.get('event') != 'tracked_command' or not start <= r['source_stamp'] <= end:
            continue
        elapsed = r['exposure_to_command_s']
        approve, issue = r['receive_to_approval_s'], r['approval_to_command_s']
        samples.append([elapsed-approve-issue, approve, issue, elapsed])
    if not samples:
        return {}
    names = ('capture_to_receive_ms', 'receive_to_approval_ms', 'approval_to_command_ms', 'total_ms')
    times = 1000.*np.asarray(samples)
    return dict(samples=len(times), p95=dict(zip(names, np.percentile(times, 95, axis=0))),
                slowest=dict(zip(names, times[np.argmax(times[:, 3])])))


def audit(directory):
    info = json.loads((directory/'configuration.json').read_text())
    meta = json.loads((directory/'combined_reference.json').read_text())
    summary = json.loads((directory/'combined.json').read_text())
    if (info.get('mode') != 'sim' or info['visual'].get('sim_servo') != 'unified'
            or meta['source'] != 'image' or not meta['smooth_start']):
        raise ValueError('仅用于有平滑起停的 QP 图像仿真')
    base = np.asarray(meta['base'])
    ref = np.loadtxt(directory/'combined_reference.csv', delimiter=',', skiprows=1)
    start, end = ref[[0, -1], 0]
    if abs(end-start-4./meta['frequency']) > .05 or np.linalg.norm(ref[-1, 1:]) > 1e-6:
        raise ValueError('四周期参考未回到起始位姿')
    ticks = read_rows(directory/'control_ticks.jsonl')
    window = [r for r in ticks if start <= r['command_stamp'] <= end+.75]
    post = [r for r in ticks if r.get('feedback_tcp_pose') is not None and end <= r['feedback_stamp'] <= end+.75]
    if not post or not window:
        raise ValueError('缺少停车段反馈')
    gap = np.diff([end, *[r['feedback_stamp'] for r in post], end+.75])
    cmd = np.diff([start, *[r['command_stamp'] for r in window], end+.75])
    poses = np.asarray([r['feedback_tcp_pose'] for r in post])
    mm = 1000*np.linalg.norm(poses[:, :3]-base[:3, 3], axis=1)
    axis = Rotation.from_quat(poses[:, 3:]).apply([0., 0., 1.])
    normal = np.rad2deg(np.arccos(np.clip(axis @ base[:3, 2], -1., 1.)))
    roll = peak_roll(base, poses[:, 3:])
    invalid = sum(bool(not r['guard_visual_mode'] or not r['active'] or r['guard'] != 'running'
                       or r['servo_code'] != 0 or r.get('stop_servo_code') or r['target_id'] != 100
                       or r['waiting'] or r['frozen'] or r['boundary'] or r.get('joint_brake_reason')
                       or min(r['joint_constraint_scale'], r['joint_bound_scale']) < .999999
                       or (r.get('task_priority') or {}).get('state') == 'brake'
                       or abs(r['speed_scale']-.5) > 1e-6) for r in window)
    covered = bool(gap.min() >= 0. and cmd.min() >= 0. and max(gap.max(), cmd.max()) <= .075)
    signature = dict(continuous=meta['continuous'], frequency=meta['frequency'],
                     tilt=round(summary['tilt_amplitude_deg']), distance=meta['distance'],
                     config=info['visual'], base=base.round(8).tolist(), tcp=info['tcp_offset'],
                     control=(directory/'control.yaml').read_text())
    motion = [r for r in window if r['command_stamp'] < end]
    expired = sum(r.get('feedforward_state') == 'expired' for r in motion)
    waiting = sum(bool(r['waiting']) for r in motion)
    age = [1000.*(r['command_stamp']-r['approved_exposure_s']) for r in motion
           if r.get('approved_exposure_s') is not None and r.get('feedforward_state') in ('active', 'expired')]
    passed = bool(summary['predictive_pass'] and covered and not invalid and
                  mm.max() < 1. and normal.max() <= 2. and np.isfinite(roll))
    return signature, dict(session=directory.name, motion_pass=summary['predictive_pass'],
                           position_max_mm=summary['position_max_mm'], hold_max_mm=float(mm.max()),
                           hold_final_mm=float(mm[-1]), hold_max_deg=float(normal.max()), hold_roll_deg=roll,
                           first_command_timing=timing(directory/'tracking.jsonl', start, end),
                           expired_ticks=expired, waiting_ticks=waiting,
                           motion_age_max_ms=max(age, default=None), hold_coverage=covered,
                           invalid_ticks=invalid, passed=passed)


def repeats(directories):
    records = [audit(p) for p in directories]
    identical = all(s == records[0][0] for s, _ in records)
    runs = [x for _, x in records]
    count = len(set(r['session'] for r in runs))
    return dict(same_conditions=identical, distinct_sessions=count, runs=runs,
                repetitions_pass=bool(identical and count >= 5 and all(r['passed'] for r in runs)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sessions', nargs='+', type=Path)
    print(json.dumps(repeats(parser.parse_args().sessions), indent=2, ensure_ascii=False))
