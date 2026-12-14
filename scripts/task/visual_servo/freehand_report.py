"""Score the same 12–40 s Y trajectory in two mock closed loops."""
import json
import numpy as np
from scipy.signal import find_peaks, savgol_filter

from .trial_report import read_rows, interpolate, path_trace


def score(directory, trace, profile):
    cfg = json.loads((directory/'configuration.json').read_text())
    cap = .150 if profile == 'freehand150' else .180
    if (cfg['mode'] != 'sim' or cfg.get('guard_visual_mode') is not True
            or cfg.get('source_sha256') != trace.digest or cfg['profile'] != profile
            or not np.isclose(cfg['control']['linear_speed'] * cfg['speed_scale'], cap)
            or cfg['zero_feedforward'] or cfg['effective_braking_delay_s'] != .16):
        raise ValueError('运行参数与自由摆板对照不符')
    events = read_rows(directory/'tracking.jsonl')
    ticks = read_rows(directory/'control_ticks.jsonl')
    endpoints = read_rows(directory/'execution_endpoint.jsonl')
    starts = [r for r in events if r.get('event') == 'trial_start']
    ends = [r for r in events if r.get('event') == 'trial_end']
    if len(starts) != 1 or len(ends) != 1 or ends[0]['stamp']-starts[0]['stamp'] < trace.duration-.05:
        raise ValueError('自由摆板轨迹未完整结束')
    start = starts[0]['stamp']
    rows = [r for r in ticks if 12 <= r['command_stamp']-start < 40]
    grid = np.arange(1200,4000)*.01
    feedback = [r for r in ticks if r['feedback_tcp_pose'] is not None]
    feedback = [r for i,r in enumerate(feedback) if i==0 or r['feedback_stamp'] != feedback[i-1]['feedback_stamp']]
    actual = interpolate(np.array([r['feedback_stamp'] for r in feedback]),
                         [r['feedback_tcp_pose'][:3] for r in feedback], grid+start, .05)
    qualified = bool(rows and actual is not None and
        max(np.diff([start+12, *[r['command_stamp'] for r in rows], start+40])) <= .05 and
        all(r['active'] and r['guard_visual_mode'] and r['guard']=='running' and r['pbvs']
            and not any((r['boundary'],r['waiting'],r['frozen'],r['joint_brake_reason'],r['view_limited']))
            and min(r['workspace_scale'],r['joint_bound_scale'],r['joint_constraint_scale']) >= 1-1e-6
            and np.isclose(r['pbvs']['speed_cap_mps'],cap) for r in rows))
    result = dict(directory=str(directory), qualified=qualified, path_trace=path_trace(events,ticks,endpoints),
                  origin=starts[0]['origin'], control=cfg['control'], source_sha256=trace.digest)
    if actual is None:
        return result
    # Derivative on a wider grid avoids introducing endpoint turns.
    wide = np.arange(1100,4100)*.01
    ref = trace.offset(grid)
    speed = savgol_filter(trace.offset(wide),25,2,deriv=1,delta=.01)[100:-100]
    fast = abs(speed)>.150
    for i in np.flatnonzero(np.diff(trace.times)>.10):
        fast &= (grid<trace.times[i]-.12)|(grid>trace.times[i+1]+.12)
    actual_y = actual[:,1]-starts[0]['origin'][1]
    turns = []
    for sign in (1,-1):
        peaks = find_peaks(sign*savgol_filter(ref,25,2),prominence=.05,distance=100)[0]
        for i in peaks:
            fast &= abs(grid-grid[i])>.30
            window = abs(grid-grid[i])<=.80
            turns.append(max(0., max(sign*actual_y[window])-max(sign*ref[window])))
    if not turns or not fast.any():
        raise ValueError('参考输入缺少快速段或换向')
    result.update(fast_y_error_p95_mm=float(1000*np.percentile(abs(actual_y-ref)[fast],95)),
                  fast_seconds=float(fast.sum()*.01), turns=len(turns),
                  worst_turn_overshoot_mm=float(1000*max(turns)))
    return result


def compare(a,b):
    usable = (all(r['qualified'] and r['path_trace'] for r in (a,b))
              and a['source_sha256']==b['source_sha256'] and np.allclose(a['origin'],b['origin'],atol=1e-5)
              and {k:v for k,v in a['control'].items() if k!='linear_speed'} ==
                  {k:v for k,v in b['control'].items() if k!='linear_speed'})
    if not usable:
        return dict(status='inconclusive')
    gain = a['fast_y_error_p95_mm']-b['fast_y_error_p95_mm']
    extra = b['worst_turn_overshoot_mm']-a['worst_turn_overshoot_mm']
    return dict(status='candidate' if gain>0 and extra<=2 else 'retain_baseline',
                fast_y_p95_reduction_mm=gain, worst_overshoot_increase_mm=extra)
