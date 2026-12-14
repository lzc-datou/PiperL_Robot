"""Headless low/medium/high A-sim runs. Uses the task launcher and mock panel only."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from std_srvs.srv import Trigger

from scripts.task.servo_tracking.trial_trajectory import FREEHAND, FreehandTrace, PROFILES
from scripts.task.visual_servo.trial_report import report
from tests.visual_servo_ros import Probe, ROOT


def run(profile, delay, tcp, use_feedforward=False, session=None, trace=None):
    root = ROOT/'outputs/tasks/visual_servo'
    cmd = [sys.executable, 'scripts/task/visual_servo/run.py', '--mode', 'sim', '--no-rviz',
           '--trial-trajectory', profile, '--trial-axis', 'y',
           '--trial-braking-delay', str(delay), '--effector-type', 'd405_connector', '--tcp-file', str(tcp)]
    if session:
        cmd.extend(['--freehand-session', str(session)])
    if not use_feedforward:
        cmd.append('--trial-zero-feedforward')
    child = subprocess.Popen(cmd, cwd=ROOT, start_new_session=True)
    p = Probe(child)
    try:
        matches = lambda: list(root.glob(f'*_sim_d92_{child.pid}'))
        p.wait(lambda: len(matches()) == 1 and (matches()[0]/'configuration.json').exists()
               and p.q is not None and p.guard.get('visual_mode') is True
               and p.status.get('mode') == p.guard.get('mode') == 'sim', 40, '仿真执行栈')
        directory, = matches()
        cfg = json.loads((directory/'configuration.json').read_text())
        if cfg.get('input_source') != 'deterministic' or cfg.get('profile') != profile:
            raise RuntimeError('轨迹源配置不匹配')
        p.owns = True
        since = time.monotonic()
        p.wait(lambda: p.status.get('servo_ready') and p.start.service_is_ready()
               and time.monotonic()-since > .6, 20, 'Servo 与模拟面板')
        future = p.start.call_async(Trigger.Request())
        p.wait(future.done, 5, '开启跟踪')
        if not future.result().success:
            raise RuntimeError(future.result().message)
        p.wait(lambda: p.status.get('active') and p.guard.get('state') == 'running', 12, 'Guard 许可')
        p.wait(lambda: not p.status.get('active') and p.guard.get('state') == 'idle',
               (trace.duration if trace else 6/PROFILES[profile][1])+12, '轨迹自动停止')
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=30)
        finally:
            p.destroy_node()
    if trace:
        from scripts.task.visual_servo.freehand_report import score
        result = score(directory, trace, profile)
        (directory/'freehand.json').write_text(json.dumps(result, indent=2))
        return result
    result = report(directory)
    (directory/'cycles.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print(directory/'cycles.json', flush=True)
    if not (result['has_five_scored_cycles'] and result['path_trace_candidate']):
        raise RuntimeError('评分或执行路径核验不完整，请查看 cycles.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=PROFILES, default='medium')
    parser.add_argument('--delays', nargs='+', type=float, choices=(.16, 0.), default=[.16, 0.])
    parser.add_argument('--use-feedforward', action='store_true', help='使用正常速度前馈，默认对照组固定零前馈')
    parser.add_argument('--tcp-file', type=Path, default=ROOT/'scripts/tools/tcp_calibration/results/'
                        'cam_connector_002/20261204_112604_757246_b61085/profile.yaml')
    parser.add_argument('--freehand-session', type=Path, help='同一条自由摆板记录依次验证 150 / 180 mm/s')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '92':
        parser.error('批量仿真使用独立 ROS Domain 92')
    rclpy.init(args=[])
    try:
        if args.freehand_session:
            from scripts.task.visual_servo.freehand_report import compare
            session = args.freehand_session.resolve()
            trace = FreehandTrace(session)
            pair = [run(profile,.16,args.tcp_file.resolve(),True,session,trace) for profile in FREEHAND]
            result = compare(*pair)
            path = Path(pair[-1]['directory'])/'freehand_comparison.json'
            path.write_text(json.dumps(dict(result=result,runs=pair),indent=2))
            print(path, result, flush=True)
            return
        for delay in args.delays:
            run(args.profile, delay, args.tcp_file.resolve(), args.use_feedforward)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
