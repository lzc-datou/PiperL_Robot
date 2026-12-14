"""Score five predeclared cycles; print JSON even for missing or interrupted cycles."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np
from scripts.task.servo_tracking.trial_trajectory import PROFILES


def read_rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream if line.strip()]


def harmonic(stamps, signal, frequency):
    phase = 2*np.pi*frequency*(stamps-stamps[0])
    design = np.column_stack([np.sin(phase), np.cos(phase), np.ones_like(phase)])
    sine, cosine, _ = np.linalg.lstsq(design, signal, rcond=None)[0]
    return np.hypot(sine, cosine), np.arctan2(cosine, sine)


def response(stamps, reference, measured, frequency, min_amplitude):
    ar, pr = harmonic(stamps, reference, frequency)
    am, pm = harmonic(stamps, measured, frequency)
    if min(ar, am) < min_amplitude:
        return None
    # Signed principal phase lag; leads and ambiguous half-period wraps remain visible.
    phase = np.angle(np.exp(1j*(pr-pm)))
    return dict(lag_ms=float(1000*phase/(2*np.pi*frequency)), amplitude_ratio=float(am/ar))


def interpolate(stamps, samples, grid, max_gap):
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        return None
    indices = np.searchsorted(stamps, grid, side='right').clip(1, len(stamps)-1)
    if grid[0] < stamps[0] or grid[-1] > stamps[-1] or np.max(stamps[indices]-stamps[indices-1]) > max_gap:
        return None
    return np.column_stack([np.interp(grid, stamps, col) for col in np.asarray(samples).T])


def path_trace(events, ticks, endpoints):
    permits = [e for e in events if e.get('event') == 'vision_motion' and e['commit'] and e['success']]
    approvals = [e for e in events if e.get('event') == 'target_approved']
    trace = None
    for r in ticks:
        if not (r.get('guard_visual_mode') and r['guard']=='running' and any(r['jog_rad_s'])):
            continue
        permits_before = [e for e in permits if e['stamp'] <= r['command_stamp'] and e['generation']==r['generation']
                          and e['epoch']==r['guard_epoch']]
        approvals_before = [e for e in approvals if e['revision']==r['approved_revision']
                            and e['generation']==r['generation'] and e['stamp']<=r['command_stamp']]
        if not (permits_before and approvals_before):
            continue
        # Downstream ROS messages do not carry a target revision. Preserve the window
        # for manual waveform verification, without inventing a causal identifier.
        endpoint = next((e for prev,e in zip(endpoints,endpoints[1:])
                         if (np.any(np.abs(e['velocities']) > 1e-7) if e.get('positions') is None else
                             np.max(np.abs(np.subtract(e['positions'],prev['positions']))) > 1e-7)
                         and r['command_stamp'] <= e['stamp'] <= r['command_stamp']+.1
                         and e['guard_epoch']==r['guard_epoch'] and e['generation']==r['generation']), None)
        if endpoint:
            trace = dict(approval=approvals_before[-1], permit=permits_before[-1], command_stamp=r['command_stamp'],
                         endpoint=endpoint, association='time_window_and_generation')
            break
    return trace


def report(directory, *, reference=None, start=None, profile=None, axis=None):
    config = json.loads((directory/'configuration.json').read_text())
    events = read_rows(directory/'tracking.jsonl')
    ticks = read_rows(directory/'control_ticks.jsonl')
    endpoints = read_rows(directory/'execution_endpoint.jsonl')
    if reference is None:
        starts = [r for r in events if r.get('event') == 'trial_start']
        if config.get('input_source') != 'deterministic' or len(starts) != 1:
            raise ValueError('A 需要单次 trial_start；B 需要同步独立 TCP 参考')
        trial = starts[0]
        profile, axis, start = trial['profile'], trial['axis'], trial['stamp']
        origin = np.array(trial['origin'][:3])
    else:
        if None in (profile, axis, start):
            raise ValueError('独立参考需要预注册的起点、档位和轴')
        with reference.open() as stream:
            external = np.array([[float(row[k]) for k in ('stamp','x','y','z')] for row in csv.DictReader(stream)])
        if not np.isfinite(external).all():
            raise ValueError('参考含无效值')
    amplitude, frequency = PROFILES[profile]
    period, j = 1/frequency, 'xyz'.index(axis)
    feedback = [r for r in ticks if r['feedback_tcp_pose'] is not None]
    feedback = [r for i,r in enumerate(feedback) if i == 0 or feedback[i-1]['feedback_stamp'] != r['feedback_stamp']]
    stamps = np.array([r['feedback_stamp'] for r in feedback])
    results = []
    for cycle in range(1, 6):
        begin, end = start+cycle*period, start+(cycle+1)*period
        rows = [r for r in ticks if begin <= r['command_stamp'] < end]
        record = dict(cycle=cycle, ticks=len(rows), status='incomplete')
        results.append(record)
        if not rows:
            continue
        times = np.array([r['command_stamp'] for r in rows])
        if max(np.diff(np.r_[begin, times, end])) > .05 or np.any(np.diff(times) <= 0):
            continue
        overlaps = Counter()
        counts = Counter()
        for r, dt in zip(rows, np.diff(np.r_[times, end])):
            flags = []
            pbvs = r.get('pbvs') or {}
            if pbvs.get('speed_capped'):
                flags.append('speed')
            if pbvs.get('slew_limited'):
                flags.append('slew')
            if r.get('joint_brake_reason') or min(r['joint_bound_scale'], r['joint_constraint_scale']) < 1-1e-6:
                flags.append('joint')
            label = '+'.join(flags) or 'none'
            overlaps[label] += dt
            counts[label] += 1
        record['constraint_seconds'] = dict(overlaps)
        record['constraint_ticks'] = dict(counts)
        record['pbvs_ticks'] = sum(r.get('pbvs') is not None for r in rows)
        record['frozen_ticks'] = sum(bool(r['frozen']) for r in rows)
        record['inactive_ticks'] = sum(not r['active'] or r['guard'] != 'running' for r in rows)
        if any('joint' in k for k in overlaps):
            record['status'] = 'joint_constrained'
            continue
        if any(r['view_limited'] or r['workspace_scale'] < 1-1e-6 for r in rows):
            record['status'] = 'view_or_workspace_constrained'
            continue
        if len({(r.get('generation'), r.get('guard_epoch'), r.get('target_id'), r.get('speed_scale'))
                for r in rows}) != 1:
            record['status'] = 'changed_identity_or_settings'
            continue
        if any(r['guard_visual_mode'] is not True or not r['active'] or r['guard'] != 'running'
               or r['frozen'] or r['waiting'] or r['boundary'] for r in rows):
            continue
        # Uniform grid of bin centres avoids extrapolation at the last boundary.
        grid = begin+(np.arange(100)+.5)*period/100
        actual = interpolate(stamps, [r['feedback_tcp_pose'][:3] for r in feedback], grid, .05)
        if actual is None:
            continue
        if reference is None:
            target = np.tile(origin, (len(grid),1))
            target[:,j] += amplitude*np.sin(2*np.pi*frequency*(grid-start))
        else:
            target = interpolate(external[:,0], external[:,1:], grid, .05)
            if target is None:
                continue
        transfer = response(grid, target[:,j], actual[:,j], frequency, .001)
        if transfer is None:
            record['status'] = 'insufficient_excitation'
            continue
        record['isolated_slew'] = ('slew' in overlaps and all('speed' not in k for k in overlaps)
                                   and record['pbvs_ticks']==len(rows))
        record.update(status='scored', **transfer, error_p95_mm=float(1000*np.percentile(
            np.linalg.norm(target-actual, axis=1),95)), overshoot_mm=float(1000*max(0.,
            actual[:,j].max()-target[:,j].max(), target[:,j].min()-actual[:,j].min())))
        if config['mode'] == 'real' and endpoints and endpoints[0].get('positions') is not None:
            output = interpolate(np.array([e['stamp'] for e in endpoints]), [e['positions'] for e in endpoints], grid, .05)
            joints = interpolate(stamps, [r['joints_rad'] for r in feedback], grid, .05)
            if output is not None and joints is not None:
                record['driver_to_feedback'] = [response(grid, q, a, frequency, .003)
                                                for q,a in zip(output.T,joints.T)]
    trace = path_trace(events, ticks, endpoints)
    timed = [e for e in events if e.get('event')=='tracked_command'
             and start+period <= e['source_stamp'] < start+6*period]
    delays = {k:float(1000*np.percentile([e[k] for e in timed],95))
              for k in ('exposure_to_command_s','receive_to_approval_s','approval_to_command_s')} if timed else {}
    return dict(command_time_p95_ms=delays, matched_commands=len(timed),
                runtime_visual_mode=config.get('guard_visual_mode'),
                profile=profile, axis=axis, start=start, cycles=results, path_trace_candidate=trace,
                has_five_scored_cycles=all(r['status']=='scored' for r in results))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--reference', type=Path, help='独立的期望 TCP 参考 CSV：stamp,x,y,z（ROS 秒、基座米）')
    parser.add_argument('--start', type=float, help='预热周期开始时的 ROS 秒')
    parser.add_argument('--profile', choices=PROFILES)
    parser.add_argument('--axis', choices=('x','y','z'))
    args = parser.parse_args()
    print(json.dumps(report(**vars(args)), ensure_ascii=False, indent=2))
