"""P4–P6 trials on an isolated mock domain. The controller sees no reference file."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys

import numpy as np
import yaml

from scripts.task.visual_servo import sim_trajectory
from scripts.task.visual_servo.sim_replay import motion_preview_config, sim_joint_limits
from tests.visual_acceptance import meets_one_mm, meets_three_mm
from tests.visual_s2r import CONFIG, OUTPUT, run_case

STANDARD = ('still', 'micro', 'translate', 'tilt', 'reversal', 'combined')
INPUTS = ('current', 'rgb', 'stress', 'legacy_center')


def profile(source, scenario, seed=1213):
    if source not in INPUTS:
        raise ValueError('未知的仿真来源')
    name = 'pnp_current_sim' if source == 'current' else 'pnp_sim'
    cfg = yaml.safe_load((CONFIG/(name+'.yaml')).read_text())
    cfg.update(board_config=str(CONFIG/'board_config.yaml'),
               servo_config=str((CONFIG/'../../servo_tracking/config/config.yaml').resolve()),
               sim_scenario=scenario)
    sim_trajectory.scenario_name(cfg)
    cfg['sim_replay']['seed'] = seed
    if source == 'stress':
        cfg['sim_replay'].update(drop_probability=.03, noise_scale=2.)
    if source == 'legacy_center':
        cfg['sim_rgb_noise'] = 'legacy_center'
    return cfg


def workpoint_at(meta, t):
    """Exact reference in base_link for the requested elapsed times. Scoring only."""
    base, distance = np.asarray(meta['base']), meta['distance']
    rate = meta.get('target_rate', 1.)
    offsets = np.array([sim_trajectory.offset_at(s*rate, meta['profile']) for s in t])
    normal = offsets[:, :3, 2] @ base[:3, :3].T
    target = base[:3, 3]+offsets[:, :3, 3] @ base[:3, :3].T+distance*(base[:3, 2]-normal)
    return target, normal


def feedback_peak(meta, records):
    """Evaluate the unshifted reference at the recorded FK timestamps as well."""
    pairs = [(x['feedback_stamp']-meta['epoch'], x['feedback_tcp_pose'][:3])
             for x in records if x.get('feedback_tcp_pose') is not None
             and 0. <= x['feedback_stamp']-meta['epoch'] < meta['duration_s']]
    if len(pairs) < 2:
        raise ValueError('缺少计分区间内的反馈 FK')
    t, tcp = map(np.asarray, zip(*pairs))
    if not np.isfinite(tcp).all() or np.any(np.diff(t) < 0.):
        raise ValueError('反馈 FK 无效或时间倒序')
    target, _ = workpoint_at(meta, t)
    error = 1000.*np.linalg.norm(tcp-target, axis=1)
    return dict(feedback_position_max_mm=float(error.max()), feedback_peak_at_s=float(t[error.argmax()]),
                feedback_samples=len(error))


def joint_metrics(meta, trace, ticks):
    """Check the external probe's native samples independently of the control loop."""
    t = np.asarray(trace['stamp_ns'])*1e-9-meta['epoch']
    duration = meta['duration_s']
    tcp, axis = trace['tcp_m'], trace['axis']
    if (t.ndim != 1 or len(t) < 2 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0.)
            or tcp.shape != (len(t), 3) or axis.shape != tcp.shape or not np.isfinite(tcp).all()
            or not np.isfinite(axis).all() or np.max(abs(np.linalg.norm(axis, axis=1)-1.)) > 1e-6):
        raise ValueError('仿真探针的关节反馈缺失、无效或时间倒序')
    valid = (t >= 0.) & (t < duration)
    if np.count_nonzero(valid) < 2:
        raise ValueError('计分区间内缺少独立关节反馈')
    # Compare FK on *identical* source timestamps, allowing sub-microsecond
    # loss in float epoch conversion, never nearest-phase alignment.
    samples = [r for r in ticks if r.get('feedback_tcp_pose') is not None]
    ts = np.array([r['feedback_stamp']-meta['epoch'] for r in samples])
    index = np.searchsorted(t, ts-1e-6)
    match = np.flatnonzero((index < len(t)) & (abs(t[np.minimum(index, len(t)-1)]-ts) <= 1e-6))
    if not len(match):
        raise ValueError('测试探针与控制日志没有共同的关节反馈时刻')
    shared = np.array([samples[i]['feedback_tcp_pose'][:3] for i in match])
    mismatch = float(np.max(np.linalg.norm(shared-tcp[index[match]], axis=1)))
    if not np.isfinite(mismatch) or mismatch > 1e-6:
        raise ValueError('相同时间戳的控制日志与独立 FK 不一致')
    target, normal = workpoint_at(meta, t[valid])
    mm = 1000.*np.linalg.norm(tcp[valid]-target, axis=1)
    angle = np.rad2deg(np.arccos(np.clip((axis[valid]*normal).sum(axis=1), -1., 1.)))
    gap = float(np.max(np.diff(np.clip(t, 0., duration))))
    return dict(probe_coverage=bool(t[0] <= 0. and t[-1] >= duration and gap <= .075),
                probe_samples=len(mm), probe_gap_ms=1000.*gap, probe_matches=len(match),
                probe_fk_difference_mm=1000.*mismatch, probe_angle_max_deg=float(angle.max()),
                probe_position_max_mm=float(mm.max()), probe_peak_at_s=float(t[valid][mm.argmax()]),
                probe_position_p95_mm=float(np.percentile(mm, 95)),
                probe_position_rms_mm=float(np.sqrt(np.mean(mm**2))))


def mock_comparison(meta, trace):
    """Compare raw JTC and per-axis delayed samples at identical stamps. Diagnostics only."""
    if 'mock_stamp_ns' not in trace:
        return {}
    raw_ns, delayed_ns = trace['mock_stamp_ns'], trace['stamp_ns']
    raw, delayed = trace['mock_tcp_m'], trace['tcp_m']
    if (raw.shape != (len(raw_ns), 3) or not np.isfinite(raw).all()
            or np.any(np.diff(raw_ns) <= 0) or np.any(np.diff(delayed_ns) <= 0)):
        raise ValueError('模拟执行器记录无效或时间倒序')
    stamps, i, j = np.intersect1d(raw_ns, delayed_ns, assume_unique=True, return_indices=True)
    t = stamps*1e-9-meta['epoch']
    valid = (t >= 0.) & (t < meta['duration_s'])
    if np.count_nonzero(valid) < 2:
        return dict(mock_matches=int(np.count_nonzero(valid)))
    a, b, t = raw[i[valid]], delayed[j[valid]], t[valid]
    goal, _ = workpoint_at(meta, t)
    before, after = (np.linalg.norm(p-goal, axis=1)*1000. for p in (a, b))
    gap = np.linalg.norm(a-b, axis=1)*1000.
    peak = after.argmax()
    return dict(mock_matches=len(t), mock_gap_ms=float(1000*np.diff(t).max()),
                mock_position_max_mm=float(before.max()), mock_paired_position_max_mm=float(after[peak]),
                mock_paired_peak_at_s=float(t[peak]), mock_at_paired_peak_mm=float(before[peak]),
                mock_separation_max_mm=float(gap.max()), mock_separation_p95_mm=float(np.percentile(gap, 95)))


def check_executor(folder, executor):
    """Verify the actual endpoint, not just the requested launch option."""
    cfg = json.loads((folder/'configuration.json').read_text())
    if (cfg['mode'] != 'sim' or cfg['joint_command_mode'] != executor+'_tracking'
            or cfg['controller'] != 'ExposureController' or cfg['joint_solver'] != 'joint_qp'
            or not cfg['connector_avoidance'] or not cfg['hierarchical_ik']):
        raise ValueError('执行模式、统一 QP 或连接件避碰与对照条件不一致')
    count = 0
    with (folder/'execution_endpoint.jsonl').open() as stream:
        for line in stream:
            sample = json.loads(line)
            if sample['topic'] != 'control/'+executor+'_reference':
                raise ValueError('跟踪指令话题不匹配')
            q = np.asarray(sample['positions'], dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('关节位置指令无效')
            if executor == 'movej':
                units = np.rad2deg(q)*1000.
                if sample['velocities'] is not None or np.max(abs(units-np.rint(units))) > 1e-7:
                    raise ValueError('MoveJ 应仅输出毫度网格上的位置')
            else:
                v = np.asarray(sample['velocities'], dtype=float)
                if v.shape != (6,) or not np.isfinite(v).all():
                    raise ValueError('MIT 速度指令无效')
            count += 1
    if not count:
        raise ValueError('缺少执行端指令')
    return count


def diagnostics(folder):
    meta = json.loads((folder/'demo_reference.json').read_text())
    epoch, duration = meta['epoch'], meta['duration_s']
    table = np.loadtxt(folder/'demo_error.csv', delimiter=',', skiprows=1, ndmin=2)
    with (folder/'tracking.jsonl').open() as stream:
        log = list(map(json.loads, stream))
        samples = [x for x in log if x.get('event') == 'trial_observation'
                   and x['active'] and 0 <= x['stamp']-epoch < duration]
    gaps = [x['bracket_s']*1000 for x in samples]
    rms = [x['reprojection_px'] for x in samples if x.get('reprojection_px') is not None]
    with (folder/'control_ticks.jsonl').open() as stream:
        records = list(map(json.loads, stream))
    ticks = [x for x in records if 0 <= x['command_stamp']-epoch < duration]
    if not ticks:
        raise ValueError('缺少计分区间内的控制样本')
    velocity = np.array([x['jog_rad_s'] for x in ticks])
    from servo_tracking.core import HARDWARE_JOINT_SPEED_LIMITS
    if velocity.shape != (len(ticks), 6) or not np.isfinite(velocity).all():
        raise ValueError('关节请求样本无效')
    peak = np.max(abs(velocity), axis=0)
    if np.any(peak > HARDWARE_JOINT_SPEED_LIMITS+1e-7):
        raise ValueError('关节请求超过厂家角速度上限')
    steps = np.diff(velocity, axis=0)
    offsets = [x['command_stamp']-x['tick_monotonic_s'] for x in ticks]
    speed = np.linalg.norm(np.diff(table[:, 3:6], axis=0), axis=1)/np.diff(table[:, 0])
    centre = np.array([sim_trajectory.offset_at(t*meta.get('target_rate', 1.), meta['profile'])[:3, 3]
                       for t in table[:, 0]])
    board_speed = np.linalg.norm(np.diff(centre, axis=0), axis=1)/np.diff(table[:, 0])
    with np.load(folder/'demo_joints.npz', allow_pickle=False) as trace:
        probe = joint_metrics(meta, trace, ticks)
        probe.update(mock_comparison(meta, trace))
    return dict(**feedback_peak(meta, records), **probe, peak_at_s=float(table[table[:, 1].argmax(), 0]),
                target_rate=meta.get('target_rate', 1.), duration_s=duration,
                target_peak_mm_s=float(speed.max()*1000), board_peak_mm_s=float(board_speed.max()*1000),
                jog_peak_deg_s=np.rad2deg(peak).tolist(),
                clock_offset_step_ms=float(np.max(abs(np.diff(offsets)), initial=0.)*1000),
                stop_reasons=[x['reason'] for x in log if x.get('event') == 'stop' and x.get('reason')
                              and 0 <= x['stamp']-epoch < duration],
                bracket_samples=len(gaps), exact_brackets=gaps.count(0.),
                bracket_ms_p95=float(np.percentile(gaps, 95)) if gaps else None,
                reprojection_px_p95=float(np.percentile(rms, 95)) if rms else None,
                jog_max_rad_s=float(np.abs(velocity).max()),
                jog_step_p95_rad_s=float(np.percentile(abs(steps), 95)) if len(steps) else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--executor', choices=('mit', 'movej'), default='mit')
    parser.add_argument('--replay-trim-ms', type=int, choices=range(1, 51), metavar='MS',
                        help='仅延迟诊断，从模拟 RGB 额外等待时间中最多扣除 1–50 ms')
    parser.add_argument('--motion-preview', action='store_true', help='MoveJ 纯仿真使用曝光历史估计执行时的工作点与法向')
    parser.add_argument('--tcp-limits', action='store_true', help='高速对照保留原 TCP 指令限幅')
    parser.add_argument('--baseline', action='store_true', help='使用原有 MoveJ 估计器做高速对照')
    parser.add_argument('--movej-lag-ms', type=int, choices=range(61), default=0, metavar='MS',
                        help='仅仿真，给 MoveJ 六轴共同追加 0–60 ms 延迟，检验预测对延迟偏差的敏感性')
    parser.add_argument('--sources', nargs='+', choices=INPUTS, default=['rgb'])
    parser.add_argument('--cases', nargs='+', choices=tuple(sim_trajectory.load()['profiles']))
    parser.add_argument('--hd', action='store_true', help='使用 D405 1280×720 标定内参渲染')
    parser.add_argument('--cycles', type=int, default=1)
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--speed-scale', type=float, help='控制倍率，指定板速时默认 1，其他批次默认 0.5')
    speed = parser.add_mutually_exclusive_group()
    speed.add_argument('--target-speed-mm-s', type=float, help='combined / sweep 板中心峰速 50–150 mm/s')
    speed.add_argument('--target-rate', type=float, default=1.,
                        help='仅改变模拟目标的时间尺度 (0.1–1)，完整走完原路径，控制器不读取该值')
    parser.add_argument('--seed', type=int, default=1213)
    parser.add_argument('--joint-acceleration', type=float, help='仅仿真，六轴角加速度上限 rad/s²')
    parser.add_argument('--joint-jerk', type=float, help='仅仿真，六轴角加加速度上限 rad/s³')
    parser.add_argument('--linear-acceleration-mps2', type=float, help='仅仿真，单独对照 TCP 平动加速度上限')
    parser.add_argument('--response-ms', type=int, choices=range(1, 101), metavar='MS')
    parser.add_argument('--prediction-gain', type=float)
    parser.add_argument('--normal-gain', type=float)
    parser.add_argument('--ff-gain', type=float)
    args = parser.parse_args()
    if any(x is not None and (not np.isfinite(x) or x <= 0.)
           for x in (args.joint_acceleration, args.joint_jerk)):
        parser.error('关节角加速度和 Jerk 必须为有限正数')
    if args.joint_jerk is not None and 'current' in args.sources:
        parser.error('Jerk 对照只支持图像仿真')
    if args.cases is None:
        args.cases = ['combined'] if args.target_speed_mm_s is not None else STANDARD
    if args.speed_scale is None:
        args.speed_scale = 1. if args.target_speed_mm_s is not None else .5
    if args.replay_trim_ms and (not args.motion_preview or args.sources != ['rgb']):
        parser.error('等待时间诊断仅支持 MoveJ 运动预测的 RGB 仿真')
    if args.motion_preview and args.ff_gain is not None:
        parser.error('运动预测由同一条拟合曲线生成位置和速度，不支持独立前馈倍率')
    if args.motion_preview and (args.executor != 'movej' or args.target_speed_mm_s is None
                                or args.baseline or args.tcp_limits):
        parser.error('运动预测需要 MoveJ 高速逐轴限速仿真')
    if args.baseline and args.tcp_limits:
        parser.error('请单独选择旧算法或 TCP 指令限幅对照')
    if (args.baseline or args.tcp_limits) and (args.executor != 'movej' or args.target_speed_mm_s is None):
        parser.error('算法对照需要 MoveJ 高速仿真')
    if args.target_speed_mm_s is not None and (
            not set(args.cases) <= {'combined', 'sweep'} or not 50. <= args.target_speed_mm_s <= 150.):
        parser.error('板中心峰速需要 --cases combined 或 sweep，范围 50–150 mm/s')
    if args.linear_acceleration_mps2 is not None and not 0. < args.linear_acceleration_mps2 <= 1.:
        parser.error('仿真加速度对照范围为 (0, 1] m/s²')
    if args.hd and 'current' in args.sources:
        parser.error('--hd 仅适用于图像仿真')
    if args.movej_lag_ms and args.executor != 'movej':
        parser.error('--movej-lag-ms 仅用于 MoveJ 对照')
    domain = os.getenv('ROS_DOMAIN_ID')
    if domain not in ('92', '94'):
        parser.error('仅允许独立仿真域 92 或 94')
    if (not 1 <= args.cycles <= 12 or not 1 <= args.repeats <= 30 or args.seed < 0
            or not .1 <= args.speed_scale <= 1. or not .1 <= args.target_rate <= 1.
            or len(set(args.sources)) != len(args.sources)
            or len(set(args.cases)) != len(args.cases)):
        parser.error('周期、重复次数、种子、倍率或分组无效')
    if args.prediction_gain is not None and not 0 < args.prediction_gain <= 16.:
        parser.error('位置增益必须在 (0, 16]')
    if args.normal_gain is not None and not 0 < args.normal_gain <= 8.:
        parser.error('法向增益必须在 (0, 8]')
    if args.ff_gain is not None and not 0 <= args.ff_gain <= 1.:
        parser.error('前馈增益必须在 [0, 1]')
    folder = OUTPUT/'pnp'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    (folder/'args.json').write_text(json.dumps(vars(args), indent=2))
    print(folder, flush=True)
    summary = {}
    for repeat in range(args.repeats):
        for source in args.sources:
            for case in args.cases:
                name = f'{source}-{case}-{repeat+1:02d}'
                path = folder/(name+'.yaml')
                data = profile(source, case, args.seed+repeat)
                sim_joint_limits(data, path, args.joint_acceleration, args.joint_jerk)
                data['tracking_executor'] = args.executor
                if args.motion_preview:
                    motion_preview_config(data)
                    if args.replay_trim_ms:
                        data['sim_replay']['processing_ms'] += args.replay_trim_ms
                if args.movej_lag_ms:
                    lag = data['sim_replay']['joint_extra_ms']
                    data['sim_replay']['joint_extra_ms'] = [x+args.movej_lag_ms for x in lag]
                if args.hd:
                    data['sim_pnp_hd'] = True
                if args.target_speed_mm_s is not None:
                    data['sim_target_speed_mm_s'] = args.target_speed_mm_s
                    data['sim_movej_preview'] = args.executor == 'movej' and not args.baseline
                    if data['sim_movej_preview']:
                        data['sim_movej_axis_limits'] = not args.tcp_limits
                if args.target_rate != 1.:
                    data['sim_target_rate'] = args.target_rate
                if args.linear_acceleration_mps2 is not None:
                    data['linear_acceleration_mps2'] = args.linear_acceleration_mps2
                if args.response_ms:
                    data['tracking_response_s'] = .001*args.response_ms
                if args.prediction_gain is not None:
                    data['sim_prediction_gain'] = args.prediction_gain
                if args.normal_gain is not None:
                    data['sim_normal_gain'] = args.normal_gain
                if args.ff_gain is not None:
                    data['mit_feedforward_gain'] = args.ff_gain
                path.write_text(yaml.safe_dump(data))
                mode = 'pose' if source == 'current' else 'image'
                row = run_case(path, domain, args.cycles, args.speed_scale, mode, record_joints=True)
                if not row.get('error'):
                    try:
                        row['endpoint_packets'] = check_executor(OUTPUT/row['session'], args.executor)
                        info = json.loads((OUTPUT/row['session']/'configuration.json').read_text())
                        row.update(joint_acceleration=info['joint_acceleration_rad_s2'],
                                   joint_jerk=info['control']['joint_jerk_limit'])
                        if ((args.joint_acceleration is not None and row['joint_acceleration'] != args.joint_acceleration)
                                or (args.joint_jerk is not None and row['joint_jerk'] != args.joint_jerk)):
                            raise ValueError('本次仿真的实际关节参数与请求不一致')
                        row.update(diagnostics(OUTPUT/row['session']))
                    except (ValueError, KeyError, OSError) as exc:
                        row['error'] = str(exc)
                row['pass_3mm'] = meets_three_mm(row)
                row.update(source=source, executor=args.executor, pass_1mm=meets_one_mm(row))
                summary[name] = row
                (folder/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False))
                print(name, {k: row.get(k) for k in (
                    'position_rms_mm', 'position_p95_mm', 'position_max_mm', 'feedback_position_max_mm',
                    'probe_position_max_mm', 'probe_peak_at_s', 'turn_overshoot_mm', 'steady_tcp_scatter_mm',
                    'solver_p99_ms', 'coverage', 'probe_coverage', 'interrupted_ticks', 'pass_1mm', 'pass_3mm', 'error')
                    if k in row}, flush=True)
    gate = 'pass_3mm' if args.target_speed_mm_s is not None and not args.motion_preview else 'pass_1mm'
    return 0 if all(x[gate] for x in summary.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
