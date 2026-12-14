"""Measure translation and normal tracking against the published mock board trajectory."""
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
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from servo_tracking.core import RobotModel
from scripts.task.visual_servo.geometry import matrix, settings
from scripts.task.visual_servo.trial_report import read_rows
from scripts.task.visual_servo.scene import combined_wave
from scripts.task.visual_servo import sim_trajectory
from tests.visual_servo_ros import Probe, ROOT
from tests.visual_acceptance import evaluate, peak_roll, speed_floor


def score(directory, base, distance, reference, frequency, smooth_start=False, continuous=False):
    ticks = read_rows(directory/'control_ticks.jsonl')
    start, end = reference[[0, -1], 0]
    grid = np.arange(start, end, .01)
    samples = reference[np.searchsorted(reference[:, 0], grid, side='right')-1]
    if continuous:
        wave = combined_wave(grid-start, frequency, smooth_start)
        tilt = 12. if np.any(reference[:, 2]) else 0.
        samples = np.column_stack((grid, sim_trajectory.load()['continuous_wave']['amplitude_mm']*.001*wave, tilt*wave))
    normal = Rotation.from_euler('x', samples[:, 2], degrees=True).apply([0, 0, 1]) @ base[:3, :3].T
    center = base[:3, 3] + distance*base[:3, 2] + samples[:, 1, None]*base[:3, 1]
    target = center-distance*normal

    feedback = [r for r in ticks if r.get('feedback_tcp_pose') is not None]
    stamps = np.array([r['feedback_stamp'] for r in feedback])
    poses = np.array([r['feedback_tcp_pose'] for r in feedback])
    if len(stamps) < 2 or np.any(np.diff(stamps) < 0):
        raise ValueError('缺少顺序有效的 TCP 反馈')
    tcp = np.column_stack([np.interp(grid, stamps, col) for col in poses[:, :3].T])
    axes = Rotation.from_quat(poses[:, 3:]).apply([0, 0, 1])
    axes = np.column_stack([np.interp(grid, stamps, col) for col in axes.T])
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    mm = 1000*np.linalg.norm(tcp-target, axis=1)
    deg = np.rad2deg(np.arccos(np.clip((axes*normal).sum(axis=1), -1, 1)))
    rows = [r for r in ticks if start <= r['command_stamp'] < end]
    missing = sum(not r['active'] or not r['guard_visual_mode'] or r['guard'] != 'running'
                  or r['frozen'] or r['waiting'] or bool(r['boundary']) for r in rows)
    joint = sum(min(r['joint_constraint_scale'], r['joint_bound_scale']) < .999999 for r in rows)
    gap = np.diff(np.r_[start, stamps[(stamps >= start) & (stamps < end)], end]).max()
    tick_gap = np.diff([start, *[r['command_stamp'] for r in rows], end]).max()
    covered = bool(stamps[0] <= start and stamps[-1] >= end and
                   max(gap, tick_gap, np.diff(reference[:, 0]).max()) <= .075)
    result = dict(continuous=continuous, frequency=frequency, tilt_amplitude_deg=float(np.max(np.abs(reference[:, 2]))), smooth_start=smooth_start, duration=end-start, position_p95_mm=float(np.percentile(mm, 95)),
                  within_1mm=float(np.mean(mm < 1.)),
                  position_1mm_pass=bool(covered and not missing and not joint and mm.max() < 1.),
                  position_max_mm=float(mm.max()), within_10mm=float(np.mean(mm <= 10)),
                  angle_p95_deg=float(np.percentile(deg, 95)), angle_max_deg=float(deg.max()),
                  guard_or_frozen_ticks=missing, joint_limited_ticks=joint, ticks=len(rows),
                  feedback_gap_ms=1000*gap, coverage=covered,
                  position_pass=bool(covered and not missing and not joint and mm.max() <= 10))
    # Project onto the commanded lateral axis at each local extremum.
    lateral = (target-base[:3, 3]) @ base[:3, 1]
    actual = (tcp-base[:3, 3]) @ base[:3, 1]
    # A continuous TCP must span both sides of a held reference step.
    step = float(1000*np.linalg.norm(np.diff(target, axis=0), axis=1).max())
    result['reference_jump_mm'] = 0. if continuous else step
    result['max_grid_step_mm'] = step
    info = json.loads((directory/'configuration.json').read_text())
    cap = info['visual']['linear_speed_mps']*max(r['speed_scale'] for r in rows)
    result['speed_bound_mm'] = speed_floor(grid, target, cap)
    result['reference_jump_lower_bound_mm'] = result['reference_jump_mm']/2.
    result['reference_feasible_1mm'] = None  # A lower bound cannot certify feasibility.
    if max(result['reference_jump_lower_bound_mm'], result['speed_bound_mm']) >= 1.:
        result['reference_feasible_1mm'] = False
    phase = 2*np.pi*frequency*(grid-start)
    basis = np.column_stack((np.sin(phase), np.cos(phase), np.ones_like(phase)))
    coefficients = np.linalg.lstsq(basis, np.column_stack((lateral, actual)), rcond=None)[0]
    if np.min(np.linalg.norm(coefficients[:2], axis=0)) > .001:
        angles = np.arctan2(coefficients[1], coefficients[0])
        result['fundamental_lag_ms'] = float(1000*np.angle(np.exp(1j*(angles[0]-angles[1])))/(2*np.pi*frequency))
    changed = np.flatnonzero(abs(np.diff(lateral)) > 1e-9)
    signs = np.sign(np.diff(lateral)[changed])
    peaks = changed[:-1][np.diff(signs) != 0]+1
    if len(peaks):
        windows = [slice(i, min(i+round(25/frequency), len(grid))) for i in peaks]
        result['turn_overshoot_mm'] = float(1000*max(
            max(0., np.max(np.sign(lateral[i])*(actual[w]-lateral[i]))) for i, w in zip(peaks, windows)))
        result['turn_peak_mm'] = float(max(mm[w].max() for w in windows))
    solves = [r['task_priority'] for r in rows if r.get('task_priority')]
    diagnostics = [r['motion_diagnostics'] for r in rows if r.get('motion_diagnostics')]
    result.update(position_rms_mm=float(np.sqrt(np.mean(mm**2))),
                  view_limited_ticks=sum(bool(r.get('view_limited')) for r in rows),
                  normal_pass=bool(covered and deg.max() <= 2.))
    if solves:
        result.update(solver_p99_ms=float(np.percentile([s['solve_ms'] for s in solves], 99)),
                      solver_brakes=sum(s['state'] != 'solved' for s in solves),
                      acceleration_limited_fraction=float(np.mean([s['acceleration_limited'] for s in solves])))
        result['normal_reserve_ticks'] = sum(s.get('normal_reserve', False) for s in solves)
        result['peak_roll_deg'] = max(abs(s.get('roll_deg', 0.)) for s in solves)
    roll = peak_roll(base, poses[(stamps >= start) & (stamps < end), 3:])
    evaluate(directory, result, rows, roll)
    if diagnostics:
        result['linear_limited_fraction'] = float(np.mean([d['linear_limited'] for d in diagnostics]))
    # Last second of the initial stationary hold, before the prescribed movement.
    still = [r for r in feedback if start-1 <= r['feedback_stamp'] < start]
    if still and all(r['guard'] == 'running' and r['active'] and not r['waiting'] and
                     not r['frozen'] and not r['boundary'] for r in still):
        times = [start-1, *[r['feedback_stamp'] for r in still], start]
        if max(np.diff(times)) <= .075:
            xyz = np.asarray([r['feedback_tcp_pose'][:3] for r in still])
            result['stationary_jitter_p95_mm'] = float(np.percentile(
                1000*np.linalg.norm(xyz-np.median(xyz, axis=0), axis=1), 95))
    approved = [r for r in rows if r['approved_target'] is not None and r['feedback_tcp_pose'] is not None]
    if approved:
        measured = np.asarray([r['feedback_tcp_pose'][:3] for r in approved])
        goal = np.asarray([r['approved_target'][:3] for r in approved])
        result['approved_to_tcp_p95_mm'] = float(np.percentile(1000*np.linalg.norm(goal-measured, axis=1), 95))
    np.savetxt(directory/'combined_error.csv', np.column_stack([grid-start, mm, deg]),
               delimiter=',', header='elapsed_s,position_mm,normal_deg', comments='')
    (directory/'combined.json').write_text(json.dumps(result, indent=2))
    return result


def run(args):
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain not in ('92', '94'):
        raise ValueError('联合仿真使用专用 Domain 92 或 94')
    cfg = settings(args.config)
    if cfg['tracking_mode'] != 'normal_align' or cfg['target'] != 'aruco':
        raise ValueError('联合仿真要求 ArUco normal_align')
    if not .05 <= args.frequency <= .8:
        raise ValueError('仿真频率范围 0.05–0.8 Hz')
    child = subprocess.Popen([sys.executable, 'scripts/task/visual_servo/run.py', '--mode', 'sim',
        '--no-rviz', '--record-trial', *(['--predictive'] if args.predictive else []), '--config', str(args.config.resolve()), '--sim-input', args.input,
        '--effector-type', 'd405_connector', '--handeye-dir', str(args.handeye_dir.resolve()),
        *(['--tcp-file', str(args.tcp_file.resolve())] if args.tcp_file else []),
        *(['--velocity-servo'] if args.velocity_servo else [])], cwd=ROOT, start_new_session=True)
    probe = Probe(child)
    model = None

    def read_model(msg):
        nonlocal model
        if model is None:
            model = RobotModel(msg.data)

    def wait_for(seconds):
        deadline = time.monotonic()+seconds
        probe.wait(lambda: time.monotonic() >= deadline, seconds+3, '轨迹回放')

    probe.create_subscription(String, '/piper_servo/robot_description', read_model,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        probe.wait(lambda: model is not None and probe.q is not None and
                   probe.status.get('mode') == probe.guard.get('mode') == 'sim' and
                   probe.guard.get('visual_mode'), 40, '仿真反馈与 Guard')
        base = matrix(model.pose(probe.q.copy()))
        probe.owns = True
        probe.marker_list = [100]
        probe.set_pose([0, 0, 0], 0)
        probe.wait(lambda: probe.status.get('servo_ready') and probe.start.service_is_ready()
                   and probe.count_subscribers('/piper_servo/arm_controller/joint_trajectory') == 1
                   and probe.status.get('source_ok'), 30, '视觉来源就绪')
        wait_for(1)
        reply = probe.call(probe.start, Trigger.Request())
        if not reply.success:
            raise RuntimeError(reply.message)
        probe.wait(lambda: probe.guard.get('state') == 'running', 30, '准备位到位与 Guard 许可')
        wait_for(2)
        directory = max((ROOT/'outputs/tasks/visual_servo').glob(f'*_sim_d{domain}_{child.pid}'))
        since = time.monotonic()
        duration = sim_trajectory.load()['continuous_wave']['cycles']/args.frequency
        reference = []

        def publish():
            elapsed = min(time.monotonic()-since, duration)
            wave = combined_wave(elapsed, args.frequency, args.smooth_start)
            y, tilt = sim_trajectory.load()['continuous_wave']['amplitude_mm']*.001*wave, 0. if args.lateral_only else 12*wave
            probe.set_pose([0, y, 0], tilt)
            reference.append((probe.get_clock().now().nanoseconds*1e-9, y, tilt))
            probe.board.publish(probe.goal)

        if args.continuous:
            accepted = []
            probe.create_subscription(Float64MultiArray, '/piper_servo/sim/wave_ack',
                                      lambda msg: accepted.append(list(msg.data)), 1)
            wave_publisher = probe.create_publisher(Float64MultiArray, '/piper_servo/sim/continuous_wave', 1)
            probe.wait(lambda: wave_publisher.get_subscription_count() == 1
                       and probe.count_publishers('/piper_servo/sim/wave_ack') == 1, 3, '模拟板订阅')
            start = probe.get_clock().now().nanoseconds*1e-9+.3
            tilt = 0. if args.lateral_only else 12.
            command = [start, args.frequency, tilt, float(args.smooth_start)]
            wave_publisher.publish(Float64MultiArray(data=command))
            probe.wait(lambda: command in accepted, .25, '模拟板确认轨迹')
            t = np.r_[np.arange(0., duration-.001, .01), duration]
            wave = combined_wave(t, args.frequency, args.smooth_start)
            reference = np.column_stack((start+t, sim_trajectory.load()['continuous_wave']['amplitude_mm']*.001*wave, tilt*wave))
            wait_for(duration+.3)
        else:
            publish()
            timer = probe.create_timer(.025, publish)
            wait_for(duration)
            probe.destroy_timer(timer)
            publish()
        wait_for(1)
        probe.call(probe.stop, Trigger.Request())
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=35)
        finally:
            probe.destroy_node()
    reference = np.array(reference)
    np.savetxt(directory/'combined_reference.csv', reference, delimiter=',',
               header='stamp,y_m,tilt_deg', comments='')
    (directory/'combined_reference.json').write_text(json.dumps(dict(base=base.tolist(),
        distance=cfg['distance_m'], source=args.input, continuous=args.continuous,
        smooth_start=args.smooth_start, frequency=args.frequency), indent=2))
    result = score(directory, base, cfg['distance_m'], reference, args.frequency, args.smooth_start, args.continuous)
    print(directory, result, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--predictive', action='store_true')
    parser.add_argument('--velocity-servo', action='store_true')
    parser.add_argument('--config', type=Path, default=ROOT/'scripts/task/visual_servo/config/combined_follow.yaml')
    parser.add_argument('--continuous', action='store_true', help='模拟板在每次曝光时按连续轨迹求值，保留原阶梯基准')
    parser.add_argument('--lateral-only', action='store_true', help='只沿板面横移，保持板面法向固定')
    parser.add_argument('--smooth-start', action='store_true')
    parser.add_argument('--frequency', type=float, default=.25)
    parser.add_argument('--input', choices=('image', 'pose'), default='image')
    parser.add_argument('--handeye-dir', type=Path,
                        default=ROOT/'scripts/tools/handeye_calibration/results/20261206_210625_540379')
    parser.add_argument('--tcp-file', type=Path, help='显式覆盖 D405 模型前端圆孔 TCP')
    args = parser.parse_args()
    rclpy.init(args=[])
    try:
        run(args)
    finally:
        rclpy.try_shutdown()
