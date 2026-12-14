"""Post-run diagnostic only. Does not participate in control or change the score."""
import argparse
import json
from pathlib import Path

import numpy as np


def step_budget(speed, acceleration, delay, tolerance=3.):
    """Peak lag for a sustained velocity step starting at rest, using mm and seconds.

    A direction unknown until the first observation cannot be tracked reliably
    by moving before that observation. In the 1-D ideal response model the best
    reachable position at t = delay + v/a is v²/(2a). This is a conditional
    bound, not a guarantee about motor accelerations or a measured plant delay.
    """
    if not np.isfinite([speed, acceleration, delay, tolerance]).all() or min(
            speed, acceleration, tolerance) <= 0 or delay < 0:
        raise ValueError('invalid step budget')
    ramp = speed**2/(2*acceleration)
    return dict(latency_budget_ms=1000*(tolerance-ramp)/speed,
                ramp_error_mm=ramp, ideal_lag_mm=speed*delay+ramp)


def analyze(directory):
    meta = json.loads((directory/'demo_reference.json').read_text())
    command = json.loads((directory/'configuration.json').read_text())
    frames = np.asarray(meta['profile']['keyframes'], dtype=float)
    times = frames[:, 0]
    velocity = np.diff(frames[:, 1:4], axis=0)/np.diff(times)[:, None]
    acceleration = 1000*meta['speed_scale']*command['control']['linear_acceleration']
    with (directory/'control_ticks.jsonl').open() as f:
        ticks = list(map(json.loads, f))
    results = []
    for j in range(1, len(velocity)):
        speed = np.linalg.norm(velocity[j])
        if np.any(velocity[j-1]) or not speed or np.any(frames[j-1:j+2, 4:]):
            continue
        start = meta['epoch']+times[j]
        first = next((r for r in ticks if r['guard'] == 'running' and not r['frozen']
                      and (r['approved_exposure_s'] or 0) > start), None)
        if first is None:
            raise ValueError('missing post-transition observation')
        delay = first['command_stamp']-start
        if delay+speed/acceleration > times[j+1]-times[j]:
            raise ValueError('step is too short for a full ramp')
        results.append(dict(at_s=times[j], speed_mm_s=speed, acceleration_mm_s2=acceleration,
                            first_exposure_ms=1000*(first['approved_exposure_s']-start),
                            first_command_ms=delay*1000, **step_budget(speed, acceleration, delay)))
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sessions', nargs='+', type=Path)
    print(json.dumps({d.name: analyze(d) for d in parser.parse_args().sessions}, indent=2))
