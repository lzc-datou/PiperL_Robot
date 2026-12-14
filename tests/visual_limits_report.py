"""Offline tracking and smoothness audit for the A-H image trials."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter
import yaml

from tests.visual_limits_batch import OUTPUT, FACTORS


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def endpoint_metrics(t, v):
    """Divided differences at actual velocity sample times, all joints pooled."""
    dt = np.diff(t)
    if not len(dt) or np.min(dt) <= 0:
        raise ValueError('endpoint timestamps')
    a = np.diff(v, axis=0)/dt[:, None]
    j = np.diff(a, axis=0)/((dt[1:]+dt[:-1])*.5)[:, None]
    out = dict(endpoint_gap_ms=dt.max()*1000)
    for key, x in [('v',v), ('a',a), ('j',j)]:
        out['ref_'+key+'_rms'] = rms(x)
        out['ref_'+key+'_peak'] = np.abs(x).max()
        out['ref_'+key+'_p95'] = np.percentile(np.abs(x),95)
    return out


def feedback_metrics(t, q, duration):
    if np.any(np.diff(t)<0) or t[0]>0 or t[-1]<duration-.01:
        raise ValueError('feedback coverage')
    keep = np.r_[np.diff(t)>0, True]
    grid = np.arange(0, duration, .01)
    positions = np.stack([np.interp(grid, t[keep], axis[keep]) for axis in q.T],axis=1)
    out = {}
    for order, key in enumerate(('v','a','j'),1):
        # Same local cubic fit across all groups. Ignore five edge points either side.
        x = savgol_filter(positions,11,3,deriv=order,delta=.01,axis=0)[5:-5]
        out['fb_'+key+'_rms'] = rms(x)
        out['fb_'+key+'_peak'] = np.abs(x).max()
        if order == 3:
            for i,axis in enumerate(x.T,1):
                out[f'j{i}_fb_jerk_rms'] = rms(axis)
    return out


def audit(root, key, data):
    group,case = key.split('_')
    folder = OUTPUT/data['session']
    meta = json.loads((folder/'demo_reference.json').read_text())
    begin, duration = meta['epoch'], meta['duration_s']
    config = json.loads((folder/'configuration.json').read_text())
    servo = yaml.safe_load(Path(config['visual']['servo_config']).read_text())
    accel = servo['joint_acceleration']
    jerk = config['control']['joint_jerk_limit']
    if (Path(meta['config']) != root/key/'visual.yaml' or accel != 1.5*FACTORS[group][2]
            or jerk != 45 or config['mode'] != 'sim' or config['speed_scale'] != .5):
        raise ValueError('unexpected config')
    with (folder/'execution_endpoint.jsonl').open() as f:
        endpoint = [x for x in map(json.loads,f) if begin<=x['stamp']<begin+duration]
    with (folder/'control_ticks.jsonl').open() as f:
        ticks = list(map(json.loads,f))
    feedback = [x for x in ticks if x.get('feedback_tcp_pose') is not None]
    running = [x for x in ticks if begin<=x['command_stamp']<begin+duration and
               x['guard']=='running' and x.get('desired_twist') is not None and x.get('motion_diagnostics')]
    delays = [d for d in data['joint_delay_ms'] if d is not None]
    out = dict(group=group,case=case,session=data['session'],window_ms=2000*accel/jerk,
               delay_ms=np.median(delays) if delays else None,
               delay_axes=len(delays),jog_v_rms=rms([x['jog_rad_s'] for x in running]))
    for field in ('position_rms_mm','position_p95_mm','position_max_mm','turn_overshoot_mm',
                  'steady_tcp_scatter_mm','angle_max_deg','angle_p95_deg','pass_3mm',
                  'acceleration_limited_fraction','solver_brakes','interrupted_ticks',
                  'servo_protection_ticks','coverage','gap_ms','solver_p99_ms','joint_limited_ticks',
                  'peak_roll_deg','exposure_p95_ms','invalid_ticks','missing_solver_ticks'):
        out[field] = data.get(field)
    desired = np.asarray([x['desired_twist'] for x in running])
    for part, block in [('linear',slice(3)), ('angular',slice(3,6))]:
        cap = config['control'][part+'_speed']*config['speed_scale']
        magnitude = np.linalg.norm(desired[:,block],axis=1)
        out[part+'_request_peak'] = magnitude.max()
        out[part+'_speed_exceeded_ticks'] = int((magnitude>cap+1e-8).sum())
        out[part+'_limited'] = np.mean([x['motion_diagnostics'][part+'_limited'] for x in running])
    out.update(endpoint_metrics(np.array([x['stamp'] for x in endpoint])-begin,
                                np.array([x['velocities'] for x in endpoint])))
    out.update(feedback_metrics(np.array([x['feedback_stamp'] for x in feedback])-begin,
                                np.array([x['joints_rad'] for x in feedback]),duration))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('roots',nargs='+',type=Path)
    args = parser.parse_args()
    rows = []
    for root in args.roots:
        root = root.resolve()
        for key,data in json.loads((root/'summary.json').read_text()).items():
            if 'error' in data:
                print(key,data['error'])
                continue
            rows.append(audit(root,key,data))
    dest = args.roots[0]/'metrics.csv'
    with dest.open('w') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    fields = ['position_rms_mm','position_p95_mm','position_max_mm','angle_max_deg',
              'ref_v_rms','ref_a_rms','ref_j_rms','fb_j_rms','delay_ms']
    print('group / n / passes / mean of',*fields)
    for group in FACTORS:
        sub = [r for r in rows if r['group']==group]
        if sub:
            print(group,len(sub),sum(r['pass_3mm'] for r in sub),
                  *[round(float(np.mean([r[k] for r in sub if r[k] is not None])),3)
                    if any(r[k] is not None for r in sub) else '-' for k in fields])


if __name__ == '__main__':
    main()
