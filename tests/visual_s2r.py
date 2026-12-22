"""Serial sim-only regression. No hardware launch mode or driver inputs."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from datetime import datetime

import numpy as np
import yaml

from scripts.task.visual_servo.response_report import report
from scripts.task.visual_servo import sim_trajectory
from tests.visual_acceptance import meets_three_mm, speed_floor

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
    reference = json.loads((folder/'demo_reference.json').read_text())
    data['scenario'] = reference['scenario']
    if 'speed_scale' in reference:
        control = json.loads((folder/'configuration.json').read_text())['control']
        table = np.loadtxt(folder/'demo_error.csv', delimiter=',', skiprows=1, ndmin=2)
        data['speed_floor_mm'] = speed_floor(table[:, 0], table[:, 3:6],
                                             control['linear_speed']*reference['speed_scale'])
    data['exposure_errors'] = exposure_errors(folder)
    timing = report(folder)
    data['prediction_timing'] = timing.get('prediction_timing')
    data['joint_delay_ms'] = [x['delay_ms'] if x else None for x in timing['jog_to_feedback'].values()]
    for leg in ('jog_to_mit', 'mit_to_feedback'):
        if leg in timing:
            data[leg+'_ms'] = [x['delay_ms'] if x else None for x in timing[leg].values()]
    if 'mit_jerk' in timing:
        data['mit_jerk'] = timing['mit_jerk']
    data['arrival_median_ms'], data['arrival_p95_ms'] = timing.get('exposure_to_receive_ms_p50_p95', [None, None])
    data['pipeline_ms_p50_p95'] = timing.get('pipeline_ms_p50_p95', {})
    with (folder/'tracking.jsonl').open() as log:
        data['still_frames'] = sum(bool(x.get('board_still')) for x in map(json.loads, log))
    return data


def run_case(path, domain, cycles, scale, source='image', *, record_joints=False):
    """Launch one isolated mock trial. Keep failed sessions in the record."""
    case, folder = path.stem, path.parent
    with (folder/(case+'.log')).open('w') as log:
        run = subprocess.run([sys.executable, '-m', 'tests.visual_demo', '--input', source,
                              '--config', str(path), '--cycles', str(cycles),
                              *(['--record-joints'] if record_joints else []),
                              '--speed-scale', str(scale)],
                             cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    lines = (folder/(case+'.log')).read_text(errors='replace').splitlines()
    # A failed launch can stop before a reference file exists. Locate this
    # process's own log, including repeated invocations of the same preset.
    sessions = [Path(line.split('日志：', 1)[1]).parent for line in lines if line.startswith('模式：sim；日志：')]
    found = [p for p in sessions if p.parent == OUTPUT and
             re.fullmatch(rf'\d{{8}}_\d{{6}}_sim_d{domain}_\d+', p.name) and p.is_dir()]
    row = {'error': 'inspect '+case+'.log'}
    if len(found) == 1:
        session = found[0]
        row.update(session=session.name, predictive_pass=False)
        try:
            if not run.returncode:
                reference = json.loads((session/'demo_reference.json').read_text())
                if Path(reference['config']).resolve() != path.resolve():
                    raise ValueError('仿真配置与本轮请求不匹配')
                row = dict(session=session.name, **results(session))
            elif (session/'demo.json').exists():
                failure = json.loads((session/'demo.json').read_text())
                row.update(error=failure.get('error', row['error']), stop_reasons=failure.get('stop_reasons'))
            else:
                row.update(error=next((line.split('，状态 ', 1)[0] for line in reversed(lines) if re.match(
                    r'^(TimeoutError|RuntimeError|ValueError|AssertionError):', line)), row['error']))
        except (OSError, ValueError, KeyError) as exc:
            row.update(error=str(exc))
    row['pass_3mm'] = meets_three_mm(row)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=CASES)
    parser.add_argument('--scenario', choices=sim_trajectory.load()['profiles'],
                        help='指定所有对照组共用的 YAML 轨迹，覆盖各组默认值')
    parser.add_argument('--cycles', type=int, default=1, choices=range(1, 13))
    parser.add_argument('--limit-mm', type=int, choices=(1, 3), default=1)
    parser.add_argument('--speed-scale', type=float, choices=(.1, .5), default=.5)
    parser.add_argument('--filter', choices=('boxcar', 'bounded'), help='视觉 QP 关节速度滤波对照')
    estimator = parser.add_mutually_exclusive_group()
    estimator.add_argument('--native-estimator', action='store_true', help='关闭仿真专用运动估计与预制动')
    estimator.add_argument('--depth-only', action='store_true', help='仅用深度趋势，不使用方形角点或预制动')
    parser.add_argument('--jerk', type=int, choices=(45, 90), help='仅在图像仿真中覆盖关节 Jerk')
    parser.add_argument('--prediction-gain', type=float, help='仅仿真：执行时刻位置反馈增益')
    parser.add_argument('--normal-gain', type=float, help='仿真法向反馈增益，取值 (0,8]')
    parser.add_argument('--response-ms', type=int, choices=range(1,101), metavar='MS')
    parser.add_argument('--correlated-center', action='store_true')
    parser.add_argument('--ff-gain', type=float)
    args = parser.parse_args()
    if args.normal_gain is not None and not 0 < args.normal_gain <= 8:
        parser.error('法向增益须在 (0,8]')
    if args.correlated_center and (args.native_estimator or args.depth_only):
        parser.error('相关噪声拟合需要方形角点仿真')
    if args.ff_gain is not None and not 0 <= args.ff_gain <= 1:
        parser.error('前馈倍率须在 [0,1]')
    if args.prediction_gain is not None and not 0 < args.prediction_gain <= 16:
        parser.error('位置增益须在 (0,16]')
    domain = os.getenv('ROS_DOMAIN_ID')
    if domain != '94' and not (domain == '92' and args.filter):
        parser.error('仅允许独立仿真域 94，显式滤波对照也支持域 92')
    folder = OUTPUT/'s2r'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print(folder, flush=True)
    summary = {}
    for case in args.cases:
        path = folder/(case+'.yaml')
        config = profile(case, args.scenario)
        if 'sim_replay' in config:
            if args.prediction_gain is not None:
                config['sim_prediction_gain'] = args.prediction_gain
            if args.normal_gain is not None:
                config['sim_normal_gain'] = args.normal_gain
            if args.response_ms:
                config['tracking_response_s'] = args.response_ms*.001
            if args.ff_gain is not None:
                config['mit_feedforward_gain'] = args.ff_gain
        if args.native_estimator:
            config.update(depth_trend=False, square_motion=False)
        elif args.depth_only:
            config.update(depth_trend=True, square_motion=False)
        if args.correlated_center and config.get('square_motion'):
            config['sim_correlated_center'] = True
        if args.filter:
            config['joint_filter'] = args.filter
        if args.jerk:
            if 'sim_replay' not in config:
                parser.error('--jerk 仅适用实机特性图像仿真')
            velocity = yaml.safe_load((CONFIG/'control_velocity.yaml').read_text())
            velocity['joint_jerk_limit'] = float(args.jerk)
            override = folder/(case+'-velocity.yaml')
            override.write_text(yaml.safe_dump(velocity))
            config['sim_velocity_config'] = str(override)
        path.write_text(yaml.safe_dump(config))
        row = run_case(path, domain, args.cycles, args.speed_scale)
        summary[case] = row
        (folder/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False))
        print(case, {k: row.get(k) for k in ('position_p95_mm','position_max_mm','turn_overshoot_mm','pass_3mm','predictive_pass','error')}, flush=True)
    key = 'pass_3mm' if args.limit_mm == 3 else 'predictive_pass'
    return 0 if all(row.get(key) for row in summary.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
