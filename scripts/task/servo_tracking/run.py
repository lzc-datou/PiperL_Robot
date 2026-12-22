#!/usr/bin/env python3
"""Task entry: explicit mode selection, process ownership, and orderly shutdown."""
import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from scripts.piperl.robot_model import PASSIVE_EFFECTORS
from scripts.task.servo_tracking.core import load_config
from scripts.task.servo_tracking.cartesian_control import TRACKING_MODES
from scripts.task.common.process_cleanup import stop_process_group
from scripts.tools.gamepad_control import panel_link


@contextmanager
def visual_panel_environment(can_lock):
    env = os.environ.copy()
    env.pop(panel_link.VISUAL_SESSION, None)
    if can_lock is not None:
        env[panel_link.VISUAL_SESSION] = panel_link.advertise(can_lock, visual=True)
    try:
        yield env
    finally:
        if can_lock is not None:
            can_lock.truncate(0)


def configure_tracking(parser, args, config, visual=None, visit=None):
    """Resolve tracking flags before opening any ROS or hardware resources."""
    normal = getattr(args, 'task_space', '') == 'position-normal'
    relief = getattr(args, 'nullspace', False)
    if args.mode == 'real' and (args.predictive or normal or config['control'].get('hierarchical_ik')):
        if not (args.predictive and visual and not visit and not args.no_rviz
                and args.effector_type == 'd405_connector' and visual.get('visual_tcp_file')
                and visual.get('handeye_dir') and not visual.get('trial_trajectory')):
            parser.error('实机预测仅开放 visual_servo 的 D405 联合跟踪，独立五维任务请使用 --mode sim')
    movej = visual and visual.get('visual_executor') == 'movej'
    if movej and (not args.predictive or config.get('fast_mode', True)):
        parser.error('MoveJ 需要视觉预测和 fast_mode=false')
    rate = getattr(args, 'movej_rate_hz', None)
    if rate is not None:
        if not movej or rate not in (100, 200):
            parser.error('频率覆盖仅适用于明确选择的 MoveJ 跟踪')
        config['rate'] = float(rate)
    if relief and not normal:
        parser.error('--nullspace 需要 --task-space position-normal')
    if normal or args.predictive:
        control = config['control']
        if visit or control['joint_command_mode'] not in TRACKING_MODES or control['algorithm'] != 'feedforward_p':
            parser.error('预测跟踪和五维任务需使用 --velocity-servo')
        if movej:
            control.update(joint_command_mode='movej_tracking', mit_kp=None, mit_kd=None)
        control.update(hierarchical_ik=True, independent_braking=True,
                       position_normal=normal, nullspace=relief)
        if args.predictive:
            control.update(acceleration_feedforward=True, adaptive_estimator=True)
    return normal


def marker_defaults(args, visual=None, visit=None):
    """Explicit profiles, visit tasks, hardware and the camera keep their own policy."""
    if visual is None and visit is None and args.mode == 'sim':
        if args.task_space is None and args.control_config is None:
            args.task_space = 'position-normal'
            args.nullspace = True
        if args.task_space == 'position-normal' and args.control_config is None:
            args.velocity_servo = args.predictive = True


def main(argv=None, *, visual=None, visit=None):
    parser = argparse.ArgumentParser(description='RViz 五维伺服与完整姿态单点，默认纯仿真，不自动使能实机')
    parser.add_argument('--movej-rate-hz', type=int, choices=(100, 200), help=argparse.SUPPRESS)
    parser.add_argument('--mode', choices=['sim', 'real'], default='sim')
    parser.add_argument('--config', type=Path, default=Path(__file__).parent/'config/config.yaml')
    parser.add_argument('--effector-type', choices=PASSIVE_EFFECTORS, help='覆盖任务配置中的末端类型')
    parser.add_argument('--control-config', type=Path, help='独立笛卡尔控制参数文件')
    if visual is None and visit is None:
        parser.add_argument('--velocity-servo', action='store_true', help='目标速度前馈、位姿反馈和关节 jerk 限制，实机通过 MIT 发速度')
        parser.add_argument('--task-space', choices=['pose', 'position-normal'], help='独立仿真连续控制默认 position-normal，单点保留完整姿态')
        parser.add_argument('--nullspace', action='store_true', help='五维任务下主动增加关节余量，D405 分层 MIT 仿真同时避让前臂')
        parser.add_argument('--tcp-file', type=Path, help='工作 TCP 的标定 profile.yaml')
    parser.add_argument('--predictive', action='store_true', help='启用预测前馈、独立制动和分层逆解')
    parser.add_argument('--no-rviz', action='store_true', help='自动化仿真验证使用；实机仍要求面板心跳')
    args = parser.parse_args(argv)
    if visit and 'observation_q' not in visit[0]:
        parser.error('访问模式仅接受四板任务配置')
    args.config = args.config.resolve()
    marker_defaults(args, visual, visit)
    velocity_mode = getattr(args, 'velocity_servo', False)
    if velocity_mode:
        if args.control_config is not None:
            parser.error('控制预设与 --control-config 只能选择一项')
        args.control_config = Path(__file__).parent/'config/control_velocity.yaml'
    if args.control_config is not None:
        args.control_config = args.control_config.expanduser().resolve()
    config = visit[1] if visit else load_config(args.config, args.control_config)
    normal = configure_tracking(parser, args, config, visual, visit)
    tcp_path = getattr(args, 'tcp_file', None)
    effector = args.effector_type or config.get('effector_type', 'none')
    if isinstance(effector, dict):
        effector = effector.get(args.mode, 'none')
    d405_sim = (visual is None and visit is None and args.mode == 'sim'
                and effector == 'd405_connector' and config.get('simulation_joint_coordinates') != 'calibrated')
    if d405_sim and not tcp_path and not any(config['tcp_offset']):
        from scripts.piperl.robot_model import d405_front_tcp
        config['tcp_offset'] = d405_front_tcp()
    if tcp_path:
        from scripts.tools.tcp_calibration.session import profile_from_file
        from scripts.tools.tcp_calibration.solver import moveit_offset
        config['tcp_offset'] = moveit_offset(profile_from_file(tcp_path.resolve()))
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from std_srvs.srv import Trigger, SetBool, Empty
    from std_msgs.msg import String
    import json
    for package in ('moveit_servo', 'piper_servo_tracking'):
        try:
            get_package_share_directory(package)
        except LookupError:
            parser.error(f'缺少 {package}；先安装依赖并运行 bash scripts/piperl/build.sh')
    locks = []
    names = [f'piper_servo_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock']
    if args.mode == 'real':
        names.append(f'piper_can_{os.getuid()}_{config["can_port"]}.lock')
    for name in names:
        lock = open(Path('/tmp')/name, 'a',
                    opener=lambda path, flags: os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('已有伺服任务或该 CAN 的控制任务运行')
        locks.append(lock)
    if args.mode == 'real':
        # An interrupted previous owner may have left a stale session marker.
        panel_link.check_lease(locks[-1])
        locks[-1].truncate(0)
    rclpy.init()
    node = rclpy.create_node('servo_task_launcher')
    deadline = time.monotonic()+1.5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if any(ns == '/piper_servo' for _, ns in node.get_node_names_and_namespaces()):
        parser.error('已有 /piper_servo 任务；请先退出旧任务')
    if args.mode == 'real':
        # Domains do not isolate a physical CAN device. Refuse existing official drivers even in other domains.
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                parts = path.read_bytes().split(b'\0')
                if any(Path(p.decode(errors='replace')).name in ('agx_arm_ctrl_single', 'agx_arm_ctrl_single_node.py') for p in parts if p):
                    parser.error('检测到已有实机驱动。请先停止原实机控制栈，再启动伺服实机模式')
            except (OSError, PermissionError):
                pass
    stop = node.create_client(Trigger, '/piper_servo/stop')
    driver_gate = node.create_client(SetBool, '/piper_servo/control_enable') if args.mode == 'real' else None
    driver_hold = node.create_client(Empty, '/piper_servo/emergency_stop') if args.mode == 'real' else None
    seen = {}
    guard_active = False
    guard_fault = None

    def guard_status(msg):
        nonlocal guard_active, guard_fault
        seen['guard'] = time.monotonic()
        status = json.loads(msg.data)
        state = status['state']
        if visual and args.predictive and args.mode == 'real' and state == 'fault' and guard_fault is None:
            # A clean launch exit does not imply the physical driver completed its hold.
            guard_fault = status.get('reason') or 'Guard fault'
            print(f'实机保护锁定：{guard_fault}', file=sys.stderr, flush=True)
        guard_active = state.startswith('joint_') or state in ('pausing', 'syncing', 'resetting', 'opening', 'running', 'paused', 'holding')
    node.create_subscription(String, '/piper_servo/guard/status', guard_status, 1)
    node.create_subscription(String, '/piper_servo/status', lambda msg: seen.update(backend=time.monotonic()), 1)
    exiting = False
    fault_exit = False
    def request_exit(signum, frame):
        nonlocal exiting
        exiting = True
    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    # Multiple isolated simulations may start within the same second.
    session_mode = 'live-sim' if visual and visual.get('live_camera_joints') else args.mode
    run_name = f'{time.strftime("%Y%m%d_%H%M%S")}_{session_mode}_d{os.environ.get("ROS_DOMAIN_ID", "0")}_{os.getpid()}'
    task_output = ('tasks/aruco_board_visit' if visit else 'tasks/visual_servo' if visual else 'servo_tracking')
    logs = ROOT/'outputs'/task_output/run_name
    logs.mkdir(parents=True, exist_ok=True)
    if velocity_mode or normal or args.predictive:
        import yaml
        args.control_config = logs/'control.yaml'
        args.control_config.write_text(yaml.safe_dump(config['control']))
    if tcp_path or d405_sim or args.movej_rate_hz is not None:
        import yaml
        raw = yaml.safe_load(args.config.read_text())
        if args.movej_rate_hz is not None:
            raw['rate'] = config['rate']
        if d405_sim:
            raw['simulation_joint_coordinates'] = 'driver'
            print('D405 仿真使用驱动零位，TCP 偏移 (m, rad)', config['tcp_offset'], flush=True)
        raw['tcp_offset'] = [float(x) for x in config['tcp_offset']]
        raw['control_config'] = config['control_config']
        args.config = logs/'servo_config.yaml'
        args.config.write_text(yaml.safe_dump(raw))
    if visit:
        import yaml
        settings, servo, control = visit
        args.config, args.control_config = logs/'servo_config.yaml', logs/'control.yaml'
        args.config.write_text(yaml.safe_dump(servo, allow_unicode=True), encoding='utf-8')
        args.control_config.write_text(yaml.safe_dump(control, allow_unicode=True), encoding='utf-8')
        effective = dict(settings, effector_type=args.effector_type or servo.get('effector_type', 'none'),
                         servo_config_file=str(args.config), control_config_file=str(args.control_config))
        (logs/'effective_config.yaml').write_text(yaml.safe_dump(effective, allow_unicode=True), encoding='utf-8')
    print(f'模式：{session_mode}；日志：{logs}/stack.log', flush=True)
    command = [sys.executable, '/opt/ros/jazzy/bin/ros2', 'launch', 'piper_servo_tracking', 'task.launch.py',
               f'mode:={args.mode}', f'config:={args.config}',
               f'rviz:={str(not args.no_rviz).lower()}']
    if normal and not (visual or visit):
        command.append(f'servo_log_dir:={logs}')
    if args.effector_type is not None:
        command.append(f'effector_type:={args.effector_type}')
    if visual:
        command.extend([f'{key}:={value}' for key, value in visual.items()])
        command.append(f'visual_log_dir:={logs}')
        if args.predictive:
            command.append('visual_predictive:=true')
    if visit:
        command.extend([f'visit_config:={logs/"effective_config.yaml"}', f'visit_log_dir:={logs}'])
    if args.control_config is not None:
        command.append(f'control_config:={args.control_config}')
    panel_lock = (locks[-1] if args.mode == 'real' and visual and
                  visual.get('visual_executor') == 'movej' and args.predictive else None)
    with (logs/'stack.log').open('w') as stream, visual_panel_environment(panel_lock) as env:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
                                   cwd=ROOT, env=env)
        try:
            while process.poll() is None and not exiting:
                rclpy.spin_once(node, timeout_sec=.1)
                if any(time.monotonic()-value > .8 for value in seen.values()):
                    print('任务节点心跳中断，正在停止', flush=True)
                    fault_exit = True
                    exiting = True
        finally:
            # Independent fallback if the watchdog process itself died; never enable hardware here.
            if driver_gate is not None and driver_gate.service_is_ready():
                future = driver_gate.call_async(SetBool.Request(data=False))
                rclpy.spin_until_future_complete(node, future, timeout_sec=.5)
            if guard_active and driver_hold is not None and driver_hold.service_is_ready():
                future = driver_hold.call_async(Empty.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=.5)
            if stop.service_is_ready():
                future = stop.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.)
                # Leave watchdog and driver alive briefly for the hold/gate-close requests.
                until = time.monotonic()+.8
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.05)
            if ((normal and args.mode == 'sim' and not args.no_rviz or visual and args.predictive)
                    and process.poll() is None):
                # Let launch notify child nodes once. A simultaneous process-group
                # interrupt can otherwise race plugin teardown. Always check
                # for leftovers with the existing process-group cleanup.
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    pass
            report = stop_process_group(process)
            if guard_fault is not None:
                report['guard_fault'] = guard_fault
                fault_exit = True
            (logs/'cleanup.json').write_text(__import__('json').dumps(report, indent=2))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if fault_exit or (process.returncode and not exiting):
        print(f'任务退出，请检查 {logs}/stack.log', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
