"""Read-only identification of the jog → measured joint path from a recorded session."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np


def rate_delay(stamps, positions, commands, requests, axis, *, segments=None):
    """Compare displacement over 80 ms windows, without crossing gaps or mixing clocks."""
    starts = np.searchsorted(stamps, stamps-.08)
    dt = stamps-stamps[starts]
    measured = (positions[:, axis]-positions[starts, axis])/np.maximum(dt, 1e-6)
    # Use the same windows for every candidate delay. Reject stale/irregular feedback.
    breaks = (np.diff(stamps) > .04) | (np.diff(commands) > .04)
    if segments is not None:
        breaks |= np.diff(segments) != 0
    gap = np.r_[0, np.cumsum(breaks)]
    before = np.searchsorted(commands, stamps[starts]-.30, side='right')-1
    keep = ((before >= 0) & (gap == gap[before]) & (dt > .06) & (dt <= .081)
            & (stamps <= commands[-1]) & (np.abs(measured) > .025))
    if keep.sum() < 50:
        return None
    velocity = requests[:, axis]
    integral = np.r_[0., np.cumsum(np.diff(commands)*velocity[:-1])]
    actual = measured[keep]
    scores = []
    for lag in np.arange(0, 301, 5):
        end = stamps[keep]-lag*.001
        commanded = (np.interp(end, commands, integral)
                     -np.interp(end-dt[keep], commands, integral))/dt[keep]
        denom = np.linalg.norm(commanded)*np.linalg.norm(actual)
        scores.append(float(commanded @ actual/max(1e-12, denom)))
    best = int(np.argmax(scores))
    return dict(samples=int(keep.sum()), delay_ms=best*5, similarity=scores[best],
                zero_delay_similarity=scores[0], interior_peak=0 < best < len(scores)-1)


def prediction_timing(delays, feedback_stamps, command_stamps):
    # Joint command to stamped encoder delay excludes the feedback age at
    # the control tick. Keep both clocks separate for prediction.
    valid = [leg['delay_ms'] for leg in delays.values()
             if leg and leg['interior_peak'] and leg['similarity'] >= .9]
    age = 1000*(command_stamps-feedback_stamps)
    return dict(
        excited_joints=len(valid),
        response_ms=float(np.median(valid)) if len(valid) >= 3 else None,
        feedback_age_ms_p50_p95=np.percentile(age, [50, 95]).tolist())


def endpoint_delay(directory, feedback_times, positions, commands, jog, segments):
    """Split the jog path at the commanded endpoint. Never bridge stops or missing samples."""
    path = directory/'execution_endpoint.jsonl'
    if not path.exists():
        return {}
    config = directory/'configuration.json'
    cfg = json.loads(config.read_text()) if config.exists() else {}
    movej = cfg.get('joint_command_mode') == 'movej_tracking'
    topic = 'control/mit_reference'
    if movej:
        topic = 'control/joint_states' if cfg.get('mode') == 'real' else 'control/movej_reference'
    with path.open() as stream:
        packets = [p for p in map(json.loads, stream) if p.get('topic') == topic]
    if len(packets) < 3:
        return {}
    try:
        t = np.asarray([p['stamp'] for p in packets], dtype=float)
        q = np.asarray([p['positions'] for p in packets], dtype=float)
        v = np.zeros_like(q) if movej else np.asarray([p['velocities'] for p in packets], dtype=float)
    except (KeyError, ValueError, TypeError):
        return {'invalid_endpoint': True}
    dt = np.diff(t)
    if (np.any(dt <= 0) or q.shape != (len(t), 6) or v.shape != q.shape
            or not all(np.isfinite(x).all() for x in (t, q, v))):
        return {'invalid_endpoint': True}
    epochs = [(p.get('generation'),p.get('guard_epoch')) for p in packets]
    cut = np.array([x != y for x,y in zip(epochs,epochs[1:])]) | (dt > .04)
    if movej:
        # Derived interval rates for correlation only. Do not label them as
        # velocity commands or estimate commanded jerk from quantized positions.
        v[:-1] = np.diff(q, axis=0)/dt[:,None]
        v[:-1][cut] = 0.
    part = np.r_[0,np.cumsum(cut)]
    # Compare matched, contiguous windows only. Keep the original timestamps for
    # each leg. These correlation estimates are not additive transport times.
    def match(stamps):
        idx = np.searchsorted(t,stamps,side='right')-1
        valid = (idx>=0) & (idx<len(t)-1)
        idx = np.clip(idx,0,len(t)-2)
        valid &= ~cut[idx]
        breaks = (np.diff(segments)!=0) | (np.diff(part[idx])!=0) | ~valid[:-1] | ~valid[1:]
        return np.r_[0,np.cumsum(breaks)]
    def sample(stamps, table):
        return np.column_stack([np.interp(stamps,t,col) for col in table.T])
    reference = sample(commands,q)
    rates = sample(commands,v)
    leg1,leg2 = match(commands),match(feedback_times)
    incoming, outgoing = ('jog_to_movej','movej_to_feedback') if movej else ('jog_to_mit','mit_to_feedback')
    result = {incoming: {}, outgoing: {}}
    for i in range(6):
        result[incoming][f'J{i+1}'] = rate_delay(commands,reference,commands,jog,i,segments=leg1)
        result[outgoing][f'J{i+1}'] = rate_delay(feedback_times,positions,commands,rates,i,
                                                        segments=leg1+leg2)
    if cfg and not movej:
        limit = cfg.get('control',{}).get('joint_jerk_limit')
        accel = np.diff(v,axis=0)/dt[:,None]
        jerk = np.diff(accel,axis=0)/(.5*(dt[1:]+dt[:-1])[:,None])
        valid = ~(cut[1:]|cut[:-1])
        valid &= (t[:-2]>=commands[0]) & (t[2:]<=commands[-1])
        # Exclude gaps in the active tracking interval, including stop ramps.
        idx = np.searchsorted(commands,t,side='right')-1
        idx = np.clip(idx,0,len(commands)-1)
        valid &= (segments[idx[2:]]==segments[idx[:-2]]) & (t[2:]-commands[idx[2:]]<.04)
        if limit and valid.any():
            result['mit_jerk'] = dict(samples=int(valid.sum()),limit=limit,
                rms=float(np.sqrt(np.mean(jerk[valid]**2))),
                near_limit_tick_fraction=float(np.mean(np.max(abs(jerk[valid]),axis=1)>=.95*limit)))
    return result


def hold_scatter(samples):
    """Within-lock variation only. No external truth about target motion."""
    segments = []
    group = []
    for row in samples:
        if not row.get('board_still'):
            group = []
            continue
        if group and (not 0 < row['stamp']-group[-1]['stamp'] <= .12 or
                      any(row.get(k) != group[-1].get(k) for k in ('generation', 'target_id'))):
            group = []
        if not group:
            segments.append(group)
        group.append(row)
    result = []
    for rows in segments:
        duration = rows[-1]['stamp']-rows[0]['stamp']
        if duration < .5 or len(rows) < 10:
            continue
        item = dict(start=rows[0]['stamp'], duration_s=duration, samples=len(rows),
                    target_id=rows[0].get('target_id'))
        for key in ('raw_center_m', 'target_m', 'control_target_m', 'tcp_m'):
            if all(r.get(key) is not None for r in rows):
                values = np.asarray([r[key] for r in rows])
                item[key[:-2]+'_scatter_mm'] = float(1000*np.linalg.norm(values.std(axis=0)))
        result.append(item)
    return result


def settled_feedback(ticks):
    """Report actual TCP variation after 150 ms of continuous zero jog."""
    runs = []
    active = []
    for row in ticks:
        if (row.get('guard') != 'running' or not row.get('active') or row.get('frozen')
                or row.get('waiting') or row.get('boundary') or row.get('servo_code') != 0
                or row.get('feedforward_state') != 'stationary_hold'
                or row.get('feedback_tcp_pose') is None or any(row['jog_rad_s'])):
            active = []
            continue
        if active and (any(active[-1].get(k) != row.get(k) for k in ('target_id', 'guard_epoch', 'generation'))
                       or not 0 < row['command_stamp']-active[-1]['command_stamp'] <= .05
                       or not 0 <= row['feedback_stamp']-active[-1]['feedback_stamp'] <= .05):
            active = []
        if not active:
            runs.append(active)
        active.append(row)
    result = []
    for run in runs:
        start = run[0]['command_stamp']+.15
        rows = [r for r in run if r['feedback_stamp'] >= start]
        if len(rows) < 10 or rows[-1]['feedback_stamp']-rows[0]['feedback_stamp'] < .1:
            continue
        p = 1000*np.asarray([r['feedback_tcp_pose'][:3] for r in rows])
        result.append(dict(start=rows[0]['feedback_stamp'], samples=len(rows),
                           duration_s=rows[-1]['feedback_stamp']-rows[0]['feedback_stamp'],
                           target_id=rows[0].get('target_id'),
                           tcp_scatter_mm=float(np.linalg.norm(p.std(axis=0))),
                           tcp_axis_ranges_mm=np.ptp(p, axis=0).tolist()))
    return result


def audit_ticks(rows):
    """Keep anomalies, including command-stamp steps, without inferring physical motion."""
    qp = [r for r in rows if (r.get('task_priority') or {}).get('solver') == 'joint_qp']
    conflicts = []
    for r in qp:
        task = r['task_priority']
        box = task.get('bounds')
        if not box:
            continue
        for j, (low, high) in enumerate(zip(box['effective_min'], box['effective_max'])):
            if low > high:
                conflicts.append(dict(joint=j+1, command_stamp=r['command_stamp'],
                                      gap_rad_s=low-high, delta_rad_s=box['delta']))
    pairs = [(a, b) for a, b in zip(rows, rows[1:])
             if all(r.get('tick_monotonic_s') is not None and r.get('command_stamp') is not None
                    for r in (a, b))]
    deviations = [b['command_stamp']-a['command_stamp']-
                  (b['tick_monotonic_s']-a['tick_monotonic_s']) for a, b in pairs]
    return dict(qp_ticks=len(qp), conflicts=conflicts,
                roll_states=Counter(r.get('roll_relief_state') or 'off' for r in qp),
                clock_pairs=len(pairs), max_clock_delta_ms=1000*max(map(abs, deviations)) if pairs else None,
                clock_anomalies=sum(abs(d) >= .1 for d in deviations))


def report(directory):
    rows = [json.loads(line) for line in (directory/'control_ticks.jsonl').open()]
    audit = audit_ticks(rows)
    # Include the transition out of running. Counting only valid tracking
    # ticks would discard exactly the warnings we are investigating.
    codes = Counter(str(r['servo_code']) for r in rows if r.get('servo_code') is not None)
    running = [r for r in rows if r.get('active') and r.get('guard') == 'running']
    timing = dict(running_ticks=len(running), waiting_ticks=sum(bool(r.get('waiting')) for r in running),
                  frozen_ticks=sum(bool(r.get('frozen')) for r in running))
    # Include gaps in observation delivery, but never bridge a Guard restart.
    pairs = [(a, b) for a, b in zip(running, running[1:])
             if a.get('guard_epoch') == b.get('guard_epoch') and a.get('generation') == b.get('generation')]
    for key in ('feedback_stamp', 'command_stamp'):
        gaps = [b[key]-a[key] for a, b in pairs if a.get(key) is not None and b.get(key) is not None]
        if gaps:
            timing[key+'_max_gap_ms'] = 1000.*max(gaps)
    selected = [(i, r) for i, r in enumerate(rows) if r['active'] and r['guard'] == 'running'
                and not r['boundary'] and not r['frozen'] and not r['waiting'] and r['joints_rad'] is not None]
    settled = settled_feedback(rows)
    rows = [r for _, r in selected]
    if len(rows) < 2:
        raise ValueError('缺少有效跟踪记录')
    t, u, q, jog = [np.asarray([r[k] for r in rows]) for k in
                    ('feedback_stamp', 'command_stamp', 'joints_rad', 'jog_rad_s')]
    if np.any(np.diff(t) < 0) or np.any(np.diff(u) <= 0):
        raise ValueError('记录时间逆序，请按会话拆分')
    # An interrupted approval or a new target may not create a long clock gap.
    keys = [(r.get('generation'), r.get('guard_epoch'), r.get('target_id')) for r in rows]
    segments = np.cumsum([j != i+1 or keys[k] != keys[k+1]
                          for k, ((i, _), (j, _)) in enumerate(zip(selected, selected[1:]))])
    segments = np.r_[0, segments]
    flags = Counter(r.get('feedforward_state') or 'unrecorded' for r in rows)
    relief = Counter(r.get('roll_relief_state', 'unrecorded') or 'off' for r in rows)
    diagnostics = [json.loads(line) for line in (directory/'tracking.jsonl').open()]
    diagnostic = [r for r in diagnostics if r.get('guard')=='running'
                  and r.get('queued_joints_rad') and r.get('measured_joints_rad')]
    audit['marker_rejections'] = Counter(r['cause'] for r in diagnostics if r.get('event') == 'marker_rejected')
    audit['loss_events'] = sum(r.get('event') == 'target_lost' for r in diagnostics)
    result = dict(source=directory.name, audit=audit, timing=timing, feedforward_states=flags, roll_relief_states=relief,
                  jog_to_feedback={
        f'J{i+1}': rate_delay(t, q, u, jog, i, segments=segments) for i in range(6)})
    result['prediction_timing'] = prediction_timing(result['jog_to_feedback'], t, u)
    result.update(endpoint_delay(directory,t,q,u,jog,segments))
    result['settled_feedback_segments'] = settled
    if codes:
        result['servo_code_ticks'] = codes
    gap = [r for r in rows if r.get('connector_gap_mm') is not None]
    if gap:
        result['connector'] = dict(samples=len(gap),
            minimum_gap_mm=min(r['connector_gap_mm'] for r in gap),
            limited_ticks=sum(r['clearance_scale'] < 1. for r in gap))
    solver = [r['task_priority'] for r in rows if r.get('task_priority')]
    motion = [r['motion_diagnostics'] for r in rows if r.get('motion_diagnostics')]
    if solver:
        result['task_priority'] = dict(samples=len(solver),
            p99_ms=float(np.percentile([s['solve_ms'] for s in solver], 99)),
            coupled_ramp_ticks=sum(bool(s.get('coupled_ramp')) for s in solver),
            fallback_count=sum(s['state'] != 'solved' for s in solver),
            joint_acceleration_limited=sum(s['acceleration_limited'] for s in solver))
    if motion:
        result['motion'] = dict(samples=len(motion),
            linear_limited=sum(d['linear_limited'] for d in motion),
            angular_limited=sum(d['angular_limited'] for d in motion),
            feedback_capped=sum(d.get('feedback_share', 1.) < 1. for d in motion))
    samples = [r for r in diagnostics if r.get('event') == 'tracking_sample']
    if samples:
        result['detected_hold_segments'] = hold_scatter(samples)
        error = np.asarray([np.subtract(r['target_m'], r['tcp_m']) for r in samples])
        mm = 1000*np.linalg.norm(error, axis=1)
        result['observed_not_ground_truth'] = dict(samples=len(samples), p95_mm=float(np.percentile(mm,95)),
            peak_mm=float(mm.max()), within_1mm=float(np.mean(mm <= 1.)))
    if diagnostic:
        delta = np.array([np.subtract(r['queued_joints_rad'], r['measured_joints_rad']) for r in diagnostic])
        result['queued_minus_measured_abs_p95_rad'] = np.percentile(abs(delta), 95, axis=0).tolist()
    commands = [r for r in diagnostics if r.get('event') == 'tracked_command']
    if commands:
        # Subtract each frame's own stages before computing percentiles.
        arrival = [1000*(r['exposure_to_command_s']-r['receive_to_approval_s']-r['approval_to_command_s'])
                   for r in commands]
        result['exposure_to_receive_ms_p50_p95'] = np.percentile(arrival, [50, 95]).tolist()
        result['pipeline_ms_p50_p95'] = {k: np.percentile([1000*r[k] for r in commands], [50,95]).tolist()
            for k in ('exposure_to_command_s','receive_to_approval_s','approval_to_command_s')}
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    print(json.dumps(report(parser.parse_args().session), indent=2))
