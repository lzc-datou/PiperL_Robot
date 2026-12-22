"""Headless ideal MoveJ comparison. No ROS nodes, CAN or physical camera."""
import argparse
from datetime import datetime
import json

import numpy as np

from tests.visual_movej_ideal import DT, OUTPUT, board_at, run


def metrics(directory, result):
    """Score every tick, including the first ramp and both sides of each jump."""
    with np.load(directory/'trace.npz') as trace:
        errors = np.maximum(trace['before_mm_deg'], trace['held_mm_deg'].max(axis=1))
        times = trace['times_s']
        expected_ticks = int(np.ceil(result['duration_s']/DT-1e-10))
        if len(times) != expected_ticks or not np.allclose(times, np.arange(len(times))*DT, rtol=0., atol=1e-12):
            raise ValueError('控制时间轴不完整')
        actual = trace['tcp']
        distance = result['distance_m']
        boards = np.array([board_at(actual[0], result['profile'], distance, t*result['rate_multiplier'])
                           for t in times])
        reference = boards[:, :3, 3]-distance*boards[:, :3, 2]
        # Sampled excursion beyond each world-axis local extremum, up to
        # the next extremum or 100 ms. Count both before/after positions.
        turns = []
        for axis in range(3):
            goal = reference[:, axis]
            changes = np.flatnonzero(np.diff(goal)[1:]*np.diff(goal)[:-1] < 0.)+1
            for i, end in zip(changes, [*changes[1:], len(goal)]):
                direction = np.sign(goal[i]-goal[i-1])
                positions = actual[i:min(i+round(.1/DT), end)+1, axis, 3]
                turns.append(max(0., 1000.*np.max((positions-goal[i])*direction)))
        return dict(tick_p95_mm_deg=np.percentile(errors, 95, axis=0).tolist(),
                    tick_rms_mm_deg=np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                    peak_time_s=times[np.argmax(errors, axis=0)].tolist(),
                    turns=len(turns), sampled_turn_overshoot_mm=max(turns, default=None),
                    meets_3mm=bool(result['position_bound_mm'] < 3. and result['normal_bound_deg'] < 2.),
                    tick_coverage=len(errors)/expected_ticks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=['sampled','rgb'], default='sampled')
    parser.add_argument('--cycles', type=int, default=10)
    parser.add_argument('--latency-ms', type=float, default=0.)
    parser.add_argument('--cases', choices=['combined', 'sweep'], nargs='+', default=['combined','sweep'])
    parser.add_argument('--speeds', type=int, nargs='+', default=[150, 100, 50])
    parser.add_argument('--phases', type=float, nargs='+', default=[0.])
    parser.add_argument('--methods', nargs='+', choices=['hold', 'linear', 'polynomial', 'metric', 'frame'], default=['polynomial'])
    args = parser.parse_args()
    if args.source == 'rgb':
        import cv2
        cv2.setNumThreads(1)
    root = OUTPUT/'multirate'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    print(root, flush=True)
    rows = []
    for scenario in args.cases:
        for speed in args.speeds:
            for phase in args.phases:
                for method in args.methods:
                    name = f'{scenario}_{speed}_{phase:g}_{method}'
                    folder = root/name
                    folder.mkdir(parents=True)
                    try:
                        result = run(folder, speed=speed, cycles=args.cycles, source=args.source,
                                     scenario=scenario, phase=phase, prediction=method, latency_ms=args.latency_ms)
                        row = dict(name=name, **result, **metrics(folder, result))
                        print(name, result['position_bound_mm'], result['normal_bound_deg'], flush=True)
                    except ValueError as exc:
                        row = dict(name=name, error=str(exc), meets_goal=False)
                        print(name, exc, flush=True)
                    rows.append(row)
                    (root/'results.json').write_text(json.dumps(rows, indent=2, allow_nan=False)+'\n')
    return 0 if all(row['meets_goal'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
