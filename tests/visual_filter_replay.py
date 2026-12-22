"""Paired replay of upstream JointJog samples, not a closed-loop plant model."""
import argparse
import json
from pathlib import Path

import numpy as np
from scripts.task.servo_tracking.joint_velocity import BoundedVelocityFilter, JointVelocityFilter


def split_commands(rows):
    previous = None
    segment = []
    for r in rows:
        active = r['active'] and r['guard']=='running' and not (
            r['waiting'] or r['frozen'] or r['boundary'])
        key = (r['generation'], r['guard_epoch'], r['target_id'])
        stamp = r['command_stamp']
        if segment and (not active or key != previous or not 0 < stamp-segment[-1][0] <= .04):
            yield segment
            segment = []
        if active:
            segment.append((stamp,r['jog_rad_s']))
        previous = key
    if segment:
        yield segment


def compare(directory):
    with (directory/'control_ticks.jsonl').open() as f:
        spans = [s for s in split_commands(map(json.loads,f)) if s[-1][0]-s[0][0] >= 1.]
    if not spans:
        raise ValueError('缺少连续一秒的有效参考')
    summary = {}
    for name,cls,jerk in [('boxcar45',JointVelocityFilter,45.),
                          ('bounded45',BoundedVelocityFilter,45.),
                          ('bounded90',BoundedVelocityFilter,90.)]:
        errors,jumps,peaks = [],[],[]
        for span in spans:
            t,goal = zip(*span)
            t = np.asarray(t)-t[0]
            v = np.array(goal)
            f = cls(3.,jerk)
            out = np.array([f.update(stamp,x,.1) for stamp,x in zip(t,v)])
            dt = np.diff(t)[:,None]
            a = np.diff(out,axis=0)/dt
            j = 2*np.diff(a,axis=0)/(dt[1:]+dt[:-1])
            # A common warm-up after each synthetic reset, never align error curves.
            keep = t>=.4
            errors.extend((out-v)[keep])
            jumps.extend(j[keep[2:]])
            peaks.append(float(np.max(abs(a))))
        summary[name] = dict(spans=len(spans),samples=len(errors),
            velocity_error_rms=float(np.sqrt(np.mean(np.square(errors)))),
            acceleration_peak=max(peaks), jerk_rms=float(np.sqrt(np.mean(np.square(jumps)))),
            jerk_peak=float(np.max(np.abs(jumps))),
            near_limit_fraction=float(np.mean(np.max(np.abs(jumps),axis=1)>=.95*jerk)))
    return summary


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sessions',nargs='+',type=Path)
    print(json.dumps({p.name:compare(p) for p in parser.parse_args().sessions},indent=2))
