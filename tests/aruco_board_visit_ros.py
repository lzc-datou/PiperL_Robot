#!/usr/bin/env python3
"""End-to-end smoke test with real ROS services and mock joint controllers."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger
import yaml

ROOT = Path(__file__).resolve().parents[1]
ENTRY = ROOT/'scripts/task/aruco_board_visit/run.py'
OUTPUTS = ROOT/'outputs/tasks/aruco_board_visit'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--velocity-servo', action='store_true')
    parser.add_argument('--config', type=Path, help='仿真布局配置')
    parser.add_argument('--initial-ids', type=int, nargs='*', help='期望在第一段开始前入队的板号')
    args = parser.parse_args()
    initial_ids = args.initial_ids if args.config or args.initial_ids is not None else [200, 400]
    rclpy.init()
    node = rclpy.create_node('aruco_board_visit_smoke')
    client = node.create_client(Trigger, '/piper_servo/start')
    controller = ActionClient(node, FollowJointTrajectory, '/piper_servo/arm_controller/follow_joint_trajectory')
    if client.service_is_ready():
        raise RuntimeError('测试 ROS Domain 中已有运动任务')
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    previous_runs = set(OUTPUTS.glob(f'*_sim_d{domain}_*'))
    command = [sys.executable, str(ENTRY), '--mode', 'sim', '--no-rviz']
    if args.velocity_servo:
        command.append('--velocity-servo')
    if args.config:
        command.extend(['--config', str(args.config.resolve())])
    process = subprocess.Popen(command, cwd=ROOT)
    try:
        started = False
        response = None
        finish_by = time.monotonic()+40.
        while not started and time.monotonic() < finish_by and process.poll() is None:
            if not client.service_is_ready() or not controller.server_is_ready():
                rclpy.spin_once(node, timeout_sec=.2)
                continue
            call = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, call, timeout_sec=1.)
            if call.done():
                response = call.result()
                started = response.success
            if not started:
                time.sleep(.3)
        if not started:
            raise RuntimeError(f'任务无法启动：{response}')
        result_path, result = None, None
        expected = expected_status = None
        visited = set()
        finish_by = time.monotonic()+180.
        while time.monotonic() < finish_by and process.poll() is None:
            candidates = [run/'summary.json' for run in OUTPUTS.glob(f'*_sim_d{domain}_{process.pid}')
                          if run not in previous_runs and (run/'summary.json').is_file()]
            if candidates:
                result_path = candidates[0]
                if expected is None:
                    settings = yaml.safe_load(result_path.with_name('effective_config.yaml').read_text())
                    allowed = set(settings['ids'])
                    expected = {board['id'] for board in settings['sim_boards']} & allowed
                    expected_status = 'complete' if expected == allowed else 'partial'
                result = json.loads(result_path.read_text())
                visited = {int(key) for key, value in result['boards'].items() if value['status'] == 'visited'}
                if result['status'] in ('complete', 'partial', 'stopped'):
                    break
            time.sleep(.25)
        if not result or result['status'] != expected_status or visited != expected:
            raise RuntimeError(f'仿真任务未完成：{result}，结果文件 {result_path}')
        events = [json.loads(line) for line in result_path.with_name('queue_events.jsonl').read_text().splitlines()]
        selected = [event for event in events if event['event'] == 'selected' and event['kind'] == 'visit']
        order = [event['board_id'] for event in selected]
        if len(order) != len(expected) or set(order) != expected:
            raise RuntimeError(f'板号重复或缺失：{order}')
        queued = [event for event in events if event['event'] == 'queued']
        cutoff = selected[0]['monotonic_s'] if selected else float('inf')
        first = [event for event in queued if event['monotonic_s'] < cutoff]
        if initial_ids is not None and ({event['board_id'] for event in first} != set(initial_ids)
                                        or any(event['source'] != 'global' for event in first)):
            raise RuntimeError(f'首批全局观测与场景不符：{first}')
        late = [event for event in queued if event['monotonic_s'] >= cutoff]
        if args.config is None and ({event['board_id'] for event in late} != {100, 300}
                                    or any(event['source'] != 'local' for event in late)):
            raise RuntimeError(f'腕部相机途中发现结果不符：{late}')
        print(f'首批 {[event["board_id"] for event in first]}，途中 {[event["board_id"] for event in late]}，'
              f'访问顺序 {order}，最终状态 {expected_status}，结果 {result_path}', flush=True)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=8.)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
