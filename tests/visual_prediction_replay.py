"""Causal one-observation-ahead comparison on historical pre-IK work points."""
import argparse
import json
from pathlib import Path

import numpy as np

from scripts.task.visual_servo.observation import WorkpointMotion


def compare(directory):
    cfg = json.loads((directory/'configuration.json').read_text())['visual']
    models = [WorkpointMotion(cfg, adaptive=flag) for flag in (False, True)]
    previous = None
    errors = []
    with (directory/'tracking.jsonl').open() as ticks:
        for line in ticks:
            row = json.loads(line)
            if row.get('event') != 'tracking_sample':
                continue
            key = row['generation'], row['target_id']
            t = row['stamp']
            point = np.array(row['control_target_m'])
            if previous and key == previous[0] and 0. < t-previous[1] <= .1:
                dt = t-previous[1]
                candidates = [previous[2]] + [p+v*dt+.5*a*dt**2 for p, v, a in previous[3]]
                errors.append(1000*np.linalg.norm(np.asarray(candidates)-point, axis=1))
            else:
                for model in models:
                    model.reset()
            # Reconstruct the historical offset before IK. A local approach
            # chosen by the feasibility check is not a new board observation.
            offset = point-np.asarray(row['center_m'])
            measured = np.asarray(row['raw_center_m'])+offset
            normal = -offset/cfg['distance_m']
            estimates = []
            for model in models:
                p, v = model.update(t, measured, point, normal=normal)
                estimates.append((p, v, model.acceleration.copy()))
            previous = key, t, point, estimates
    if not errors:
        raise ValueError('没有连续审批记录')
    result = dict(pairs=len(errors), source=directory.name)
    for name, mm in zip(('hold', 'baseline', 'adaptive'), np.asarray(errors).T):
        result[name] = dict(rms_mm=float(np.sqrt(np.mean(mm**2))), p95_mm=float(np.percentile(mm, 95)),
                            peak_mm=float(mm.max()))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    print(json.dumps(compare(parser.parse_args().directory), indent=2))

