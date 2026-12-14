"""Measure a continuous, single-axis reciprocating tracking trial in base_link."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.signal import find_peaks


def measure(rows):
    groups = []
    commands = []
    for row in rows:
        if row.get('event') == 'tracked_command':
            commands.append(row)
        if row.get('event') != 'tracking_sample':
            continue
        if (not groups or not 0 < row['stamp']-groups[-1][-1]['stamp'] <= .25
                or row['target_id'] != groups[-1][-1]['target_id']
                or row['generation'] != groups[-1][-1]['generation']):
            groups.append([])
        groups[-1].append(row)
    reports = []
    for group in groups:
        stamps = np.array([r['stamp'] for r in group])
        if len(group) < 20 or stamps[-1]-stamps[0] < 2:
            continue
        goal = np.array([r.get('control_target_m', r['target_m']) for r in group])
        actual = np.array([r['tcp_m'] for r in group])
        _, weights, axes = np.linalg.svd(goal-goal.mean(axis=0), full_matrices=False)
        if weights[0] < 1e-8 or weights[0]**2 < .8*(weights @ weights):
            continue
        # Project both traces onto the principal excursion and compare at equal source times.
        dt = float(np.median(np.diff(stamps)))
        grid = np.arange(stamps[0], stamps[-1], dt)
        target = np.interp(grid, stamps, goal @ axes[0])
        tcp = np.interp(grid, stamps, actual @ axes[0])
        span = np.ptp(target)
        if span < .010 or np.ptp(tcp) < .002:
            continue
        prominence = max(.003, .12*span)
        maxima = find_peaks(target, prominence=prominence)[0]
        minima = find_peaks(-target, prominence=prominence)[0]
        turns = sorted([(i, 1) for i in maxima]+[(i, -1) for i in minima])
        if len(turns) < 2:
            continue
        last = min(int(1.5/dt), len(grid)//4)
        if last < 1:
            continue
        # Keep the comparison interval constant for every candidate delay.
        costs = [np.mean(np.square(tcp[last:]-target[last-k:len(target)-k])) for k in range(last+1)]
        lag = int(np.argmin(costs))
        velocity = np.gradient(target, dt)
        moving = np.abs(velocity) >= max(.003, .1*np.percentile(np.abs(velocity), 90))
        if not np.any(moving):
            continue
        trailing = (target[moving]-tcp[moving])*np.sign(velocity[moving])
        overshoot = [max(0., float(np.max(sign*(tcp[i:j]-target[i]))))
                     for (i, sign), (j, _) in zip(turns, turns[1:])]
        report = dict(start_s=float(stamps[0]), duration_s=float(stamps[-1]-stamps[0]),
                      target_id=group[0]['target_id'], samples=len(group), turns=len(turns),
                      sample_interval_ms=1000*dt, lag_ms=1000*dt*lag,
                      lag_at_search_limit=lag==last, median_trailing_mm=1000*float(np.median(trailing)),
                      worst_reversal_overshoot_mm=1000*max(overshoot))
        selected = [r for r in commands if stamps[0] <= r['source_stamp'] <= stamps[-1]]
        for key in ('exposure_to_command_s', 'receive_to_approval_s', 'approval_to_command_s'):
            if selected:
                report[key.removesuffix('_s')+'_p95_ms'] = float(1000*np.percentile([r[key] for r in selected], 95))
        reports.append(report)
    return reports


def joint_response(rows):
    """Estimate per-joint velocity lag on the common clock in an uninterrupted trial."""
    if len(rows) < 100:
        return []
    stamps = np.array([r['command_stamp'] for r in rows])
    feedback = np.array([r['feedback_stamp'] for r in rows])
    fresh = np.r_[True, np.diff(feedback) > 0]
    feedback = feedback[fresh]
    if (len(feedback) < 20 or np.any(np.diff(feedback) <= 0) or np.max(np.diff(feedback)) > .1
            or stamps[-1]-stamps[0] < 3):
        return []
    position = np.array([r['joints_rad'] for r in rows])[fresh]
    jog = np.array([r['jog_rad_s'] for r in rows])
    dt = max(.01, float(np.median(np.diff(feedback))), float(np.median(np.diff(stamps))))
    grid = np.arange(max(stamps[0], feedback[0])+.04, min(stamps[-1], feedback[-1])-.04, dt)
    last = int(.6/dt)
    if last < 1 or len(grid) < last+20:
        return []
    reports = []
    for j in range(jog.shape[1]):
        command = np.interp(grid, stamps, jog[:, j])
        # A centred difference attributes velocity to the midpoint of the feedback interval.
        measured = (np.interp(grid+.04, feedback, position[:, j]) -
                    np.interp(grid-.04, feedback, position[:, j]))/.08
        if min(command.max(), -command.min(), measured.max(), -measured.min()) < .015:
            continue
        response = measured[last:] - measured[last:].mean()
        scores = []
        for k in range(last+1):
            part = command[last-k:len(grid)-k]
            part = part-part.mean()
            scores.append(float(part @ response/max(1e-12, np.linalg.norm(part)*np.linalg.norm(response))))
        best = int(np.argmax(scores))
        reports.append(dict(joint=j+1, start_s=float(stamps[0]), lag_ms=1000*dt*best,
                            correlation=scores[best], at_search_limit=best==last))
    return reports


def trial_summary(rows, ticks):
    """Adjacent exposure steps by tracking state, and acceleration limiting per PBVS tick."""
    observations = {}
    previous = None
    for row in rows:
        if row.get('event') != 'trial_observation':
            continue
        group = (row['active'], row['generation'], row['target_id'])
        if previous and group == previous[0] and 0 < row['stamp']-previous[1]['stamp'] <= .22:
            old = previous[1]
            phase = ('tracking' if row['active'] else 'preview', row['target_id'])
            values = observations.setdefault(phase, {})
            for key, label in [('raw_center_m', 'center_step_mm'), ('geometry_target_m', 'geometry_goal_step_mm')]:
                values.setdefault(label, []).append(1000*np.linalg.norm(np.subtract(row[key], old[key])))
            for key in ('raw_normal', 'filtered_normal'):
                if row[key] is not None and old[key] is not None:
                    angle = np.rad2deg(np.arccos(np.clip(np.dot(row[key], old[key]), -1., 1.)))
                    values.setdefault(key+'_step_deg', []).append(angle)
        previous = group, row
    counts = [0, 0, 0]
    scales = set()
    responses, segment = [], []
    for row in ticks:
        eligible = row['active'] and row['guard'] == 'running' and not row['frozen'] and row['joints_rad'] is not None
        if segment and (not eligible or row['generation'] != segment[-1]['generation']
                        or not 0 < row['command_stamp']-segment[-1]['command_stamp'] <= .1):
            responses.extend(joint_response(segment))
            segment = []
        if eligible:
            segment.append(row)
        if row['guard'] != 'running' or row['frozen'] or row['desired_twist'] is None:
            continue
        difference = np.subtract(row['desired_twist'], row['limited_twist'])
        counts[0] += 1
        counts[1] += int(np.linalg.norm(difference[:3]) > 1e-8)
        counts[2] += int(np.linalg.norm(difference[3:]) > 1e-8)
        scales.add(row['speed_scale'])
    responses.extend(joint_response(segment))
    return dict(joint_velocity_response=responses, observations=[dict(phase=phase, target_id=target_id, **{
        key: dict(pairs=len(samples), p50=float(np.median(samples)), p95=float(np.percentile(samples, 95)))
        for key, samples in values.items()}) for (phase, target_id), values in observations.items()],
        pbvs_ticks=counts[0], speed_scales=sorted(scales),
        linear_slew_limited_fraction=counts[1]/counts[0] if counts[0] else None,
        angular_slew_limited_fraction=counts[2]/counts[0] if counts[0] else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tracking_jsonl', type=Path)
    parser.add_argument('--trial', action='store_true', help='汇总静止观测、逐拍加速度限幅和往返指标')
    args = parser.parse_args()
    with args.tracking_jsonl.open() as stream:
        reports = measure(json.loads(line) for line in stream if line.strip())
    if args.trial:
        tick_path = args.tracking_jsonl.with_name('control_ticks.jsonl')
        if not tick_path.is_file():
            parser.error('本次会话没有逐拍记录，试验启动时须指定 --linear-acceleration-mps2')
        with args.tracking_jsonl.open() as stream, tick_path.open() as ticks:
            reports = dict(reciprocating=reports, **trial_summary(map(json.loads, stream), map(json.loads, ticks)))
    print(json.dumps(reports, ensure_ascii=False, indent=2))
