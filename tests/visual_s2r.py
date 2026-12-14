"""Serial sim-only regression. No hardware launch mode or driver inputs."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime

import numpy as np
import yaml

from scripts.task.visual_servo.response_report import report
from scripts.task.visual_servo import sim_trajectory
from tests.visual_acceptance import meets_three_mm

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'scripts/task/visual_servo/config'
OUTPUT = ROOT/'outputs/tasks/visual_servo'
CASES = ('ideal', 'delay', 'baseline', 'still', 'micro', 'translate', 'tilt', 'reversal', 'combined', 'stress')


def profile(case, scenario=None):
    ideal = case == 'ideal'
    data = yaml.safe_load((CONFIG/('combined_qp_sim.yaml' if ideal else 'sim_realistic.yaml')).read_text())
    data.update(board_config=str(CONFIG/'board_config.yaml'),
                servo_config=str((CONFIG/'../../servo_tracking/config/config.yaml').resolve()))
    if not ideal:
        data['tcp_file'] = str((CONFIG/data['tcp_file']).resolve())
        if case == 'delay':
            data['sim_replay']['noise_scale'] = 0.
        if case == 'baseline':
            data['depth_trend'] = False
            data['square_motion'] = False
        if case == 'stress':
            data['sim_replay'].update(drop_probability=.03, depth_holes=.02, depth_step_mm=.1, rgb_depth_skew_ms=5.)
    # Select a single YAML profile for a comparison, regardless of the controller.
    fixed = ('still', 'micro', 'translate', 'tilt', 'reversal')
    name = scenario or (case if case in fixed else sim_trajectory.scenario_name(data))
    data['sim_scenario'] = name
    sim_trajectory.scenario_name(data)
    return data


def exposure_errors(folder):
    """Compare at exposure timestamps only. Never time-shift the scored TCP."""
    epoch = json.loads((folder/'demo_reference.json').read_text())['epoch']
    table = np.loadtxt(folder/'demo_error.csv', delimiter=',', skiprows=1, ndmin=2)
    with (folder/'tracking.jsonl').open() as log:
        frames = [r for r in map(json.loads, log) if r.get('event') == 'tracking_sample'
                  and table[0, 0] <= r['stamp']-epoch <= table[-1, 0]]
    if not frames:
        return {'frames': 0}
    stamps = [r['stamp']-epoch for r in frames]
    truth = np.column_stack([np.interp(stamps, table[:, 0], col) for col in table[:, 3:6].T])
    metrics = {'frames': len(frames)}
    for label, key in [('raw', 'target_m'), ('estimate', 'control_target_m'), ('feedback', 'tcp_m')]:
        error = 1000*np.linalg.norm([r[key] for r in frames]-truth, axis=1)
        metrics[label] = dict(p95_mm=float(np.percentile(error, 95)), peak_mm=float(error.max()))
    return metrics


def results(folder):
    data = json.loads((folder/'demo.json').read_text())
    data['scenario'] = json.loads((folder/'demo_reference.json').read_text())['scenario']
    data['exposure_errors'] = exposure_errors(folder)
    timing = report(folder)
    data['joint_delay_ms'] = [x['delay_ms'] if x else None for x in timing['jog_to_feedback'].values()]
    data['arrival_median_ms'], data['arrival_p95_ms'] = timing.get('exposure_to_receive_ms_p50_p95', [None, None])
    data['pipeline_ms_p50_p95'] = timing.get('pipeline_ms_p50_p95', {})
    with (folder/'tracking.jsonl').open() as log:
        data['still_frames'] = sum(bool(x.get('board_still')) for x in map(json.loads, log))
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=CASES)
    parser.add_argument('--scenario', choices=sim_trajectory.load()['profiles'],
                        help='指定所有对照组共用的 YAML 轨迹，覆盖各组默认值')
    parser.add_argument('--cycles', type=int, default=1, choices=range(1, 13))
    parser.add_argument('--limit-mm', type=int, choices=(1, 3), default=1)
    args = parser.parse_args()
    if os.getenv('ROS_DOMAIN_ID') != '94':
        parser.error('仅允许独立仿真域 94')
    folder = OUTPUT/'s2r'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print(folder, flush=True)
    summary = {}
    for case in args.cases:
        path = folder/(case+'.yaml')
        path.write_text(yaml.safe_dump(profile(case, args.scenario)))
        with (folder/(case+'.log')).open('w') as log:
            run = subprocess.run([sys.executable, '-m', 'tests.visual_demo', '--input', 'image',
                                  '--config', str(path), '--cycles', str(args.cycles), '--speed-scale', '0.5'],
                                 cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        found = [m.parent for m in OUTPUT.glob('*_sim_d94_*/demo_reference.json')
                 if json.loads(m.read_text()).get('config') == str(path)]
        row = {'error': 'inspect '+case+'.log'}
        if not run.returncode and len(found) == 1:
            try:
                row = dict(session=found[0].name, **results(found[0]))
            except (OSError, ValueError, KeyError) as exc:
                row = dict(session=found[0].name, predictive_pass=False, error=str(exc))
        elif len(found) == 1 and (found[0]/'demo.json').exists():
            failure = json.loads((found[0]/'demo.json').read_text())
            row.update(session=found[0].name, predictive_pass=False,
                       error=failure.get('error', row['error']), stop_reasons=failure.get('stop_reasons'))
        row['pass_3mm'] = meets_three_mm(row)
        summary[case] = row
        (folder/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False))
        print(case, {k: row.get(k) for k in ('position_p95_mm','position_max_mm','turn_overshoot_mm','pass_3mm','predictive_pass','error')}, flush=True)
    key = 'pass_3mm' if args.limit_mm == 3 else 'predictive_pass'
    return 0 if all(row.get(key) for row in summary.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
