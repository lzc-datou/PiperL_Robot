"""Measure the built-in RViz demo, with no trajectory data supplied to the controller."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from piper_servo_tracking.msg import SimTrackingResult

from servo_tracking.core import RobotModel
from scripts.task.visual_servo.geometry import matrix, settings
from scripts.task.visual_servo import sim_trajectory
from scripts.task.visual_servo.trial_report import read_rows
from tests.visual_servo_ros import Probe, ROOT
from tests.visual_acceptance import evaluate, peak_roll


def reference_offset(meta, t):
    if 'profile' in meta:
        return sim_trajectory.offset_at(t*meta.get('target_rate', 1.), meta['profile'])
    return sim_trajectory.demo_offset(t, dynamic=True, scenario=meta.get('scenario', 'combined'))


def verify_tool(links, poses, profile):
    """Cross-check URDF tcp_link with the selected physical point and axes."""
    if profile is not None:
        flange_tcp = np.eye(4)
        flange_tcp[:3, :3] = Rotation.from_quat(profile['orientation_xyzw']).as_matrix()
        flange_tcp[:3, 3] = profile['position_m']
        if not np.allclose(links @ flange_tcp, poses, atol=1e-7, rtol=0.):
            raise ValueError('工作 TCP 与法兰和标定档案不符')
    else:
        # The legacy connector's local +Y runs through the front rim.
        rim = (links @ np.array([0., .082, -.060, 1.]))[:, :3]
        if (not np.allclose(poses[:, :3, 3], rim, atol=1e-7, rtol=0.) or
                not np.allclose(poses[:, :3, 2], links[:, :3, 1], atol=1e-7, rtol=0.)):
            raise ValueError('工作 TCP 或 Z 轴与连接件前端圆孔不符')


def score(directory):
    meta = json.loads((directory/'demo_reference.json').read_text())
    start, base = meta['epoch'], np.array(meta['base'])
    duration = meta.get('duration_s', 8*meta['cycles'])
    grid = np.arange(0., duration, .01)
    board = np.array([reference_offset(meta, t) for t in grid])
    normal = board[:, :3, 2] @ base[:3, :3].T
    center = base[:3, 3] + meta['distance']*base[:3, 2] + board[:, :3, 3] @ base[:3, :3].T
    target = center-meta['distance']*normal
    ticks = read_rows(directory/'control_ticks.jsonl')
    rows = [r for r in ticks if 0 <= r['command_stamp']-start < duration]
    samples = [r for r in ticks if r.get('feedback_tcp_pose') is not None]
    stamps = np.array([r['feedback_stamp']-start for r in samples])
    if len(stamps) < 2 or np.any(np.diff(stamps) < 0):
        raise ValueError('反馈缺失或乱序')
    poses = np.array([r['feedback_tcp_pose'] for r in samples])
    axes = Rotation.from_quat(poses[:, 3:]).apply([0, 0, 1])
    tcp, actual = [np.column_stack([np.interp(grid, stamps, col) for col in a.T])
                   for a in (poses[:, :3], axes)]
    actual /= np.linalg.norm(actual, axis=1)[:, None]
    mm = 1000*np.linalg.norm(tcp-target, axis=1)
    deg = np.rad2deg(np.arccos(np.clip((actual*normal).sum(axis=1), -1, 1)))
    np.savetxt(directory/'demo_error.csv', np.column_stack([grid, mm, deg, target, tcp]),
               delimiter=',', header='elapsed_s,position_mm,normal_deg,ref_x,ref_y,ref_z,tcp_x,tcp_y,tcp_z', comments='')
    running = [r for r in rows if r['guard'] == 'running']
    if not running:
        stops = [r.get('reason') for r in read_rows(directory/'tracking.jsonl') if r.get('event') == 'stop']
        (directory/'demo.json').write_text(json.dumps(dict(predictive_pass=False, coverage=False,
            error='计分期间无 running 样本', stop_reasons=stops), ensure_ascii=False, indent=2))
        raise RuntimeError(f'计分期间无 running 样本，停止记录 {stops}')
    commands = np.array([r['command_stamp']-start for r in rows])
    gap = max(np.diff(np.clip(stamps, 0, duration)).max(), np.diff(np.r_[0, commands, duration]).max())
    exposure = [1000*(r['command_stamp']-r['approved_exposure_s']) for r in running
                if r['approved_exposure_s'] is not None and not r['frozen']]
    solved = [r['task_priority'] for r in running if r.get('task_priority')]
    scales = [r['speed_scale'] for r in rows]
    if 'speed_scale' in meta and (not scales or not np.allclose(scales, meta['speed_scale'], atol=1e-6, rtol=0.)):
        raise ValueError('实测速度倍率与请求不符')
    result = dict(position_p95_mm=float(np.percentile(mm, 95)), position_max_mm=float(mm.max()),
                  position_rms_mm=float(np.sqrt(np.mean(mm**2))), within_1mm=float(np.mean(mm < 1.)),
                  angle_p95_deg=float(np.percentile(deg, 95)), angle_max_deg=float(deg.max()),
                  first_run_s=running[0]['command_stamp']-start, ticks=len(rows), gap_ms=1000*gap,
                  coverage=bool(stamps[0] <= 0 and stamps[-1] >= duration and gap <= .075),
                  exposure_p95_ms=float(np.percentile(exposure, 95)) if exposure else None,
                  frozen_ticks=sum(bool(r['frozen']) for r in rows),
                  interrupted_ticks=sum(bool(r['boundary'] or r['servo_code'] or r['waiting']
                       or not r['active'] or r['guard'] != 'running') for r in rows if r['command_stamp']>=running[0]['command_stamp']),
                  view_limited_ticks=sum(bool(r['view_limited']) for r in running),
                  periodic_ticks=sum(bool(r['estimated_oscillation_hz']) for r in running),
                  relief_ticks=sum(r['roll_relief_state'] in ('active', 'avoiding') for r in running),
                  joint_limited_ticks=sum(min(r['joint_constraint_scale'],r['joint_bound_scale'])<.999999 for r in running))
    if solved:
        result.update(solver_p99_ms=float(np.percentile([s['solve_ms'] for s in solved],99)),
                      solver_brakes=sum(s['state']!='solved' for s in solved),
                      peak_roll_deg=max(abs(s['roll_deg']) for s in solved),
                      acceleration_limited_fraction=float(np.mean([s['acceleration_limited'] for s in solved])))
    # For the multi-axis demo, report the largest excursion beyond a local
    # extremum on each initial tool axis up to the next turn (at most 1 s).
    overshoot = []
    for ref, measured in zip((target @ base[:3, :3]).T, (tcp @ base[:3, :3]).T):
        changed = np.flatnonzero(abs(np.diff(ref)) > 1e-10)
        turns = changed[:-1][np.diff(np.sign(np.diff(ref)[changed])) != 0]+1
        for index, end in zip(turns, [*turns[1:], len(grid)]):
            direction = np.sign(ref[index]-ref[index-1])
            excess = direction*(measured[index:min(end, index+100)]-ref[index])
            overshoot.append(1000.*max(0., float(excess.max())))
    if meta.get('scenario') == 'still':
        result['steady_tcp_scatter_mm'] = float(1000*np.linalg.norm(np.std(tcp[grid >= 2], axis=0)))
    if overshoot:
        result['turn_overshoot_mm'] = max(overshoot)
    roll = peak_roll(base, poses[(stamps >= 0.) & (stamps < duration), 3:])
    evaluate(directory, result, rows, roll)
    (directory/'demo.json').write_text(json.dumps(result, indent=2))
    print(directory, result, flush=True)


def stop_start_score(directory, stages, base):
    """Score fixed plateaus against independent scene offsets, including the initial approach."""
    rows = [r for r in read_rows(directory/'control_ticks.jsonl') if r['active']]
    result = []
    for start, end, z in stages:
        ticks = [r for r in rows if start <= r['command_stamp'] < end and r.get('feedback_tcp_pose')]
        if len(ticks) < 100:
            raise RuntimeError('静态阶段反馈不完整')
        target = base[:3, 3] + z*base[:3, 2]
        errors = 1000*np.linalg.norm(np.array([r['feedback_tcp_pose'][:3] for r in ticks])-target, axis=1)
        result.append(dict(z_m=z, initial_mm=float(errors[0]), final_mm=float(np.max(errors[-20:])),
                           ticks=len(ticks), boundary=sum(bool(r['boundary']) for r in ticks),
                           qp_brakes=sum((r.get('task_priority') or {}).get('state') == 'brake' for r in ticks),
                           unexpected_zero=int(sum(r['guard']=='running' and e > 10 and
                               r.get('approved_target') is not None and
                               np.linalg.norm(np.subtract(r['approved_target'][:3], r['feedback_tcp_pose'][:3])) > .01 and
                               (r.get('motion_diagnostics') or {}).get('feedback_weight') == 0
                               and not np.any(r['jog_rad_s']) for r, e in zip(ticks, errors)))))
    (directory/'stop_start.json').write_text(json.dumps(result, indent=2))
    print(directory, result, flush=True)
    if any(x['initial_mm'] < 20 or x['final_mm'] > 3 or x['boundary'] or x['qp_brakes']
           or x['unexpected_zero'] for x in result):
        raise RuntimeError('静止接近与换向未通过')


def run(args):
    domain = os.environ.get('ROS_DOMAIN_ID')
    cfg = settings(args.config)
    if (domain not in ('92', '94') or not cfg.get('sim_dynamic_board') or cfg['target'] != 'aruco'
            or cfg['tracking_mode'] != 'normal_align' or not 1 <= args.cycles <= 12):
        raise ValueError('请使用独立 Domain 92/94，动态 ArUco 仿真，1–12 周期')
    profile = None
    child = subprocess.Popen([sys.executable, 'scripts/task/visual_servo/run.py', '--mode', 'sim',
        *([] if args.rviz else ['--no-rviz']), '--record-trial', *([] if args.legacy else ['--predictive']), '--config', str(args.config.resolve()),
        '--sim-input', args.input, '--effector-type', 'd405_connector',
        '--velocity-servo', '--executor', cfg.get('tracking_executor', 'mit')], cwd=ROOT, start_new_session=True)
    probe = Probe(child, record_joints=args.record_joints)
    model, mount, epoch = None, None, []
    displayed = []
    paired = args.rviz and args.input == 'image' and cfg.get('sim_local_rgbd')

    def capture_reference(msg):
        stamp = msg.header.stamp.sec+1e-9*msg.header.stamp.nanosec
        age_ms = 1000.*(probe.get_clock().now().nanoseconds*1e-9-stamp)
        displayed.append((stamp, age_ms, msg))

    def read_model(msg):
        nonlocal model, mount
        if model is None:
            model = RobotModel(msg.data)
            mount = RobotModel(msg.data, tip='terminal_connector_link')

    probe.create_subscription(String, '/piper_servo/robot_description', read_model,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    probe.create_subscription(Float64, '/piper_servo/sim/demo_epoch', lambda msg: epoch.append(msg.data), 1)
    try:
        probe.wait(lambda: model is not None and probe.q is not None and
                   probe.status.get('mode') == probe.guard.get('mode') == 'sim' and
                   probe.guard.get('visual_mode'), 40, '仿真反馈与 Guard')
        base = matrix(model.pose(probe.q.copy()))
        probe.owns = True
        probe.marker_list = [100] if cfg.get('pose_source') in ('rgb_pnp', 'sim_current') else [100, 200]
        probe.wait(lambda: probe.status.get('servo_ready') and probe.start.service_is_ready()
                   and probe.count_subscribers('/piper_servo/arm_controller/joint_trajectory') == 1
                   and probe.status.get('source_ok') and 100 in probe.status.get('visual_detected_ids', []),
                   30, '视觉来源就绪')
        if args.rviz:
            topic = '/piper_servo/sim/tracking_reference' if paired else '/piper_servo/target_robot_state'
            probe.wait(lambda: probe.count_subscribers(topic) > 0
                       and (args.input != 'image' or probe.count_subscribers('/piper_servo/vision/preview') > 0),
                       35, 'RViz 目标显示与图像预览订阅')
            if paired:
                # Read what RViz actually applied, rather than the input of its display.
                probe.create_subscription(SimTrackingResult, '/piper_servo/sim/displayed_tracking',
                                          capture_reference, 5)
        if args.speed_scale is not None:
            slider = probe.create_publisher(Float64, '/piper_servo/speed_scale', 1)
            probe.wait(lambda: slider.get_subscription_count() > 0, 5, '速度滑块订阅')
            slider.publish(Float64(data=args.speed_scale))
            probe.wait(lambda: abs(probe.status.get('speed_scale', -1.)-args.speed_scale) < 1e-6,
                       5, '确认仿真速度倍率')
        # Let DDS match the Jog and Servo trajectory subscribers before the
        # first start, as with the interactive panel.
        if args.stop_start:
            probe.set_pose([0., 0., .092], 0.)
        ready_at = time.monotonic()+1.5
        probe.wait(lambda: time.monotonic() >= ready_at, 3, '仿真连接稳定')
        if cfg.get('pose_source') in ('rgb_pnp', 'sim_current'):
            # The switch service can reply before MoveIt's state monitor has
            # received its first post-start update. Never arm a stalled mock.
            probe.wait(lambda: probe.servo_status is not None, 5, '等待仿真 Servo 首个状态')
        reply = probe.call(probe.start, Trigger.Request())
        if not reply.success:
            raise RuntimeError(reply.message)
        if args.stop_start:
            probe.wait(lambda: probe.guard.get('state') == 'running', 20, '静态板启动')
            directory = max((ROOT/'outputs/tasks/visual_servo').glob(f'*_sim_d{domain}_{child.pid}'))
            stages = []
            previous = .092
            for z in (.092, .035, .075, 0.):
                start = probe.get_clock().now().nanoseconds*1e-9
                # An instantaneous board jump would test visibility loss rather than tracking.
                ramp = 0. if z == previous else max(1.5, 1.8*abs(z-previous)/(.3*probe.status['speed_scale']))
                if ramp:
                    def move_board():
                        t = min(1., (probe.get_clock().now().nanoseconds*1e-9-start)/ramp)
                        probe.set_pose([0., 0., previous+(z-previous)*(.5-.5*np.cos(np.pi*t))], 0.)
                        return t >= 1.
                    probe.wait(move_board, ramp+2, '连续移板')
                previous = z
                duration = ramp+2.+.11/(.30*probe.status['speed_scale'])
                probe.wait(lambda: probe.get_clock().now().nanoseconds*1e-9 >= start+duration,
                           duration+3, '远距离接近、保持和换向')
                stages.append((start, start+duration, z))
        else:
            probe.wait(lambda: epoch and probe.guard.get('state') == 'running', 30, '演示启动')
            directory = max((ROOT/'outputs/tasks/visual_servo').glob(f'*_sim_d{domain}_{child.pid}'))
            name = sim_trajectory.scenario_name(cfg)
            meta = dict(epoch=epoch[0], cycles=args.cycles, scenario=name,
                        profile=sim_trajectory.load()['profiles'][name], base=base.tolist(), distance=cfg['distance_m'],
                        config=str(args.config), legacy=args.legacy, source=args.input, rviz=args.rviz,
                        target_rate=cfg.get('sim_target_rate', 1.),
                        speed_scale=args.speed_scale if args.speed_scale is not None else cfg['default_speed_scale'])
            # Cover the same path and phase at every target rate, with no time shift.
            duration = sim_trajectory.trial_duration(meta['profile'], args.cycles)/meta['target_rate']
            meta['duration_s'] = duration
            (directory/'demo_reference.json').write_text(json.dumps(meta, indent=2))
            probe.wait(lambda: probe.get_clock().now().nanoseconds*1e-9 >= epoch[0]+duration+.3,
                       duration+3, '演示完成')
        if args.stop_start:
            (directory/'stop_start_reference.json').write_text(json.dumps(dict(
                base=base.tolist(), stages=stages, speed_scale=probe.status['speed_scale']), indent=2))
        probe.call(probe.stop, Trigger.Request())
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=35)
        finally:
            probe.destroy_node()
    if args.stop_start:
        return stop_start_score(directory, stages, base)
    if probe.joint_history:
        # Retain each original sample received by the external test probe.
        # Compute its FK after shutdown, outside the controller and ROS loop.
        stamps, joints = zip(*probe.joint_history)
        transforms = model.transforms(np.asarray(joints))
        upstream = {}
        if probe.mock_history:
            times, raw = zip(*probe.mock_history)
            raw = np.asarray(raw)
            upstream = dict(mock_stamp_ns=np.asarray(times, np.int64), mock_q_rad=raw,
                            mock_tcp_m=model.transforms(raw)[:, :3, 3])
        np.savez_compressed(directory/'demo_joints.npz', stamp_ns=np.asarray(stamps, np.int64),
                            q_rad=np.asarray(joints), tcp_m=transforms[:, :3, 3], axis=transforms[:, :3, 2],
                            **upstream)
        verify_tool(mount.transforms(np.asarray(joints)), transforms, profile)
    score(directory)
    if paired:
        check_display(directory, model, mount, displayed, meta, profile)


def check_display(directory, model, mount, displayed, meta, profile=None):
    start, base, duration = meta['epoch'], np.array(meta['base']), meta.get('duration_s', 8.*meta['cycles'])
    rows = [(t-start, age, msg) for t, age, msg in displayed if 0 <= t-start < duration]
    if len(rows) < 2:
        raise ValueError('RViz 未返回同帧模型数据')
    times, ages, frames = zip(*rows)
    gaps = np.diff([0., *times, duration])
    if min(gaps) < 0. or any(f.header.frame_id != 'base_link' for f in frames):
        raise ValueError('黄模采样乱序或坐标系错误')
    offsets = np.array([reference_offset(meta, t) for t in times])
    n = offsets[:, :3, 2] @ base[:3, :3].T
    truth = base[:3, 3]+offsets[:, :3, 3] @ base[:3, :3].T+meta['distance']*(base[:3, 2]-n)
    actual = model.transforms(np.array([m.feedback for m in frames]))
    ghost = model.transforms(np.array([m.target for m in frames]))
    valid = np.array([m.has_target and m.solved for m in frames])
    for keys, poses in [('feedback', actual), ('target', ghost)]:
        links = mount.transforms(np.array([getattr(m, keys) for m in frames]))
        verify_tool(links, poses, profile)
    centers = truth+meta['distance']*n
    axis_mm = 1000.*np.linalg.norm(np.cross(centers-actual[:, :3, 3], actual[:, :3, 2]), axis=1)

    def errors(m):
        return (1000.*np.linalg.norm(m[:, :3, 3]-truth, axis=1),
                np.rad2deg(np.arccos(np.clip((m[:, :3, 2]*n).sum(axis=1), -1., 1.))))
    target_mm, target_deg = errors(ghost)
    tcp_mm, tcp_deg = errors(actual)
    np.savetxt(directory/'display.csv', np.column_stack([times, ages, valid, target_mm, target_deg,
               tcp_mm, tcp_deg, truth, ghost[:, :3, 3], actual[:, :3, 3], axis_mm]), delimiter=',', comments='',
               header='elapsed_s,age_ms,solved,ghost_mm,ghost_deg,tcp_mm,tcp_deg,'
                      'ref_x,ref_y,ref_z,ghost_x,ghost_y,ghost_z,tcp_x,tcp_y,tcp_z,axis_to_center_mm')
    if not valid.all():
        raise ValueError(f'黄模缺失或逆解失败 {sum(~valid)}/{len(rows)} 帧')
    if max(target_mm) > .002 or max(target_deg) > .001:
        raise ValueError('黄模正解与该时刻独立板参考不符')
    if (not np.allclose(tcp_mm, [m.position_error_mm for m in frames], atol=1e-6, rtol=0) or
            not np.allclose(tcp_deg, [m.normal_error_deg for m in frames], atol=1e-5, rtol=0)):
        raise ValueError('显示误差未使用同刻 TCP 与仿真板')
    feedback = {round(1e6*(r['feedback_stamp']-start)): r['feedback_tcp_pose'][:3]
                for r in read_rows(directory/'control_ticks.jsonl') if r.get('feedback_tcp_pose')}
    checked = [np.linalg.norm(tf[:3, 3]-feedback[round(1e6*t)]) for t, tf in zip(times, actual)
               if round(1e6*t) in feedback]
    if not checked or max(checked) > 1e-7:
        raise ValueError('原色机械臂与同时间戳的反馈正解不符')
    print(f'工作 TCP 轴线距板中心 P95 {np.percentile(axis_mm,95):.3f} mm，最大绘制间隔 {1000*max(gaps):.1f} ms')
    if max(gaps) > .25:
        raise ValueError('黄模采样中断超过 250 ms')
    print(f'RViz 同帧 {len(frames)} 帧，黄模偏差峰值 {max(target_mm):.6f} mm / {max(target_deg):.6f}°，'
          f'同刻反馈核对 {len(checked)} 帧，采样到复核 P95 {np.percentile(ages,95):.1f} ms', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'scripts/task/visual_servo/config/combined_follow.yaml')
    parser.add_argument('--rviz', action='store_true', help='包含 RViz 和识别预览的负载')
    parser.add_argument('--stop-start', action='store_true', help='静止接近、保持、反向移板与再启动')
    parser.add_argument('--legacy', action='store_true')
    parser.add_argument('--speed-scale', type=float, help='模拟面板速度倍率，范围 0.1–1')
    parser.add_argument('--cycles', type=int, default=2)
    parser.add_argument('--input', choices=('image', 'pose'), default='image')
    parser.add_argument('--record-joints', action='store_true', help='独立记录每条收到的模拟关节反馈并在退出后复算 FK')
    args = parser.parse_args()
    if args.speed_scale is not None and not .1 <= args.speed_scale <= 1.:
        parser.error('速度倍率须在 0.1–1 内')
    rclpy.init(args=[])
    try:
        run(args)
    finally:
        rclpy.try_shutdown()
