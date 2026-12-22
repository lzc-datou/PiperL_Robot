#!/usr/bin/env python3
"""Modes: offline demo, read-only evdev, isolated mock stack, guarded real stack."""
import argparse
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import signal
import sys
import time

ROOT=Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path: sys.path.insert(0,str(ROOT))
from scripts.piperl.robot_model import PASSIVE_EFFECTORS
from scripts.tools.gamepad_control.settings import load_tool_config, load_input_profile, TOOL_CONFIG_PATH
from scripts.tools.gamepad_control.input_adapter import EvdevInput, TRANSPORT_BUSES


def _exec_window(app, window):
    """Deliver terminal exit requests through Qt, including the guarded close path."""
    from PyQt5 import QtCore
    close_requested = False

    def request_close(signum, frame):
        nonlocal close_requested
        # Raising KeyboardInterrupt inside a PyQt slot can stop its event loop.
        # Let Qt process the normal close event on its next timer tick instead.
        close_requested = True

    def poll_close():
        nonlocal close_requested
        if close_requested:
            close_requested = False
            window.close()

    previous = {sig: signal.signal(sig, request_close)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    timer = QtCore.QTimer()
    timer.timeout.connect(poll_close)
    timer.start(50)
    window.show()
    try:
        return app.exec_()
    finally:
        timer.stop()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def _acquire(mode,can_port):
    names=[f'piper_servo_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID","0")}.lock']
    if mode=='real': names.append(f'piper_can_{os.getuid()}_{can_port}.lock')
    handles=[]
    try:
        for name in names:
            handle=open(Path('/tmp')/name, 'a', opener=lambda path, flags: os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600))
            handles.append(handle)
            try: fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError: raise RuntimeError('已有伺服任务或该 CAN 的控制任务运行')
    except BaseException:
        for handle in handles:
            handle.close()
        raise
    return handles


def _preflight_ros(mode,can_port):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=None
    ready=False
    try:
        node=rclpy.create_node('gamepad_launcher_preflight')
        deadline=time.monotonic()+1.2
        while time.monotonic()<deadline: rclpy.spin_once(node,timeout_sec=.05)
        if any(ns=='/piper_servo' for _,ns in node.get_node_names_and_namespaces()):
            raise RuntimeError('当前 ROS domain 已有 /piper_servo 控制栈')
        if mode=='real':
            for path in Path('/proc').glob('[0-9]*/cmdline'):
                try:
                    parts=path.read_bytes().split(b'\0')
                    if any(Path(p.decode(errors='replace')).name in ('agx_arm_ctrl_single','agx_arm_ctrl_single_node.py') for p in parts if p):
                        raise RuntimeError('检测到已有官方实机驱动；拒绝占用共享 CAN')
                except (OSError,PermissionError): pass
        ready=True
    finally:
        try:
            if node is not None: node.destroy_node()
        finally:
            if not ready and rclpy.ok(): rclpy.shutdown()
    return rclpy


def _run_stack(args,parser):
    from PyQt5 import QtWidgets,QtCore
    from scripts.tools.gamepad_control.app import GamepadWindow
    from scripts.tools.gamepad_control.stack_supervisor import start_stack, stop_stack
    config_path=TOOL_CONFIG_PATH
    gp=load_tool_config(config_path)
    if args.mode=='real' and (args.input_source!='evdev' or not args.verified_link or not args.verified_mapping):
        parser.error('实机要求 evdev 输入，并分别完成连接断链验证和轴/按键映射校准；使用 --verified-link --verified-mapping 明确确认')
    if args.mode=='real' and args.input_source=='fixture': parser.error('实机模式禁止输入 fixture')
    if args.input_source=='fixture' and args.mode!='sim': parser.error('fixture 只允许纯仿真')
    if args.input_source=='evdev':
        adapter=EvdevInput(load_input_profile())
        candidates, error=adapter.devices(args.device)
        # A transport selector may start before the pad wakes up. The ROS
        # input reader keeps scanning the same transport while the UI is open.
        if not candidates and args.device and args.device not in TRANSPORT_BUSES:
            parser.error(error)
        try: adapter._choose_device(candidates)
        except ValueError as exc: parser.error(str(exc))
    command=[sys.executable,'/opt/ros/jazzy/bin/ros2','launch','piper_servo_tracking','task.launch.py',
        f'mode:={args.mode}',f'gamepad:=true',
        f'rviz:={str(getattr(args, "rviz", args.mode == "sim")).lower()}',
        f'gamepad_input_source:={args.input_source}',
        f'gamepad_link_verified:={str(args.verified_link).lower()}',
        f'gamepad_mapping_verified:={str(args.verified_mapping).lower()}',
        f'gamepad_config:={config_path}']
    if effector := getattr(args, 'effector_type', None):
        command.append(f'effector_type:={effector}')
    # An omitted device uses the launch file's default/automatic selection.
    # ROS 2 rejects an explicitly empty CLI argument such as gamepad_device:=.
    if args.device:
        command.append(f'gamepad_device:={args.device}')
    # Resolve the same file for the launcher lock and the ROS launch process.
    from scripts.task.servo_tracking.core import load_config
    servo_config = Path(__file__).resolve().parents[2]/'task/servo_tracking/config/config.yaml'
    port = load_config(servo_config)['can_port']
    command.append(f'config:={servo_config}')
    with ExitStack() as lifetime:
        leases = _acquire(args.mode, port)
        for handle in leases:
            lifetime.callback(handle.close)
        if args.mode == 'real':
            from scripts.tools.gamepad_control.panel_link import advertise, SESSION
            os.environ[SESSION] = advertise(leases[-1])
            lifetime.callback(leases[-1].truncate, 0)
            lifetime.callback(os.environ.pop, SESSION, None)
        # Qt and ROS initialization can fail. Finish all UI setup before any
        # independent ROS processes exist, and register every cleanup at once.
        app=QtWidgets.QApplication(sys.argv[:1])
        rclpy_module=_preflight_ros(args.mode,port)
        lifetime.callback(lambda: rclpy_module.shutdown() if rclpy_module.ok() else None)
        from scripts.tools.gamepad_control.ros_bridge import init_bridge
        bridge=init_bridge()
        lifetime.callback(bridge.destroy_node)
        window=GamepadWindow(args.mode,bridge=bridge,config=gp,device_selector=args.device)
        logs=ROOT/'outputs/gamepad_control'/f'{time.strftime("%Y%m%d_%H%M%S")}_{args.mode}_d{os.environ.get("ROS_DOMAIN_ID","0")}_{os.getpid()}'
        logs.mkdir(parents=True,exist_ok=True)
        if getattr(args, 'trace_can_timing', False):
            command.append(f'gamepad_can_timing_file:={logs / "joint_feedback_can.log"}')
        logfile=lifetime.enter_context((logs/'stack.log').open('w',encoding='utf-8'))
        process, lifeline=start_stack(command, logfile, logs)
        lifetime.callback(stop_stack, process, lifeline, logs)
        monitor=QtCore.QTimer(window)
        def check_stack():
            if process.poll() is not None and not window.close_requested_at:
                window.report_stack_exit(process.returncode, logs / 'stack.log')
                monitor.stop()
        monitor.timeout.connect(check_stack); monitor.start(250)
        return _exec_window(app, window)


def main():
    parser=argparse.ArgumentParser(description='PiPER-L 手柄控制：单轴与基座坐标系笛卡尔速度点动')
    parser.add_argument('--mode',choices=('demo','input','sim','real'),default='demo')
    parser.add_argument('--trace-can-timing', action='store_true', help='实机记录三组关节位置 CAN 帧及接收时间')
    parser.add_argument('--effector-type', choices=PASSIVE_EFFECTORS, help='覆盖仿真或实机使用的末端类型')
    parser.add_argument('--device',help='bluetooth 自动查找蓝牙手柄，usb 自动查找 USB 手柄；也可指定 /dev/input/eventN 或 by-id 路径')
    parser.add_argument('--list-devices', action='store_true', help='列出可读的兼容手柄设备并退出，不打开窗口或启动 ROS')
    parser.add_argument('--input-source',choices=('fixture','evdev'),default=None,help='sim 默认使用标记为 fixture 的虚拟中立输入')
    parser.add_argument('--rviz', action=argparse.BooleanOptionalAction, default=None,
                        help='显示三维机械臂；sim 默认开启，--no-rviz 可关闭，real 默认关闭')
    parser.add_argument('--verified-link',action='store_true',help='仅在已实测当前连接模式断链检测后用于 real')
    parser.add_argument('--verified-mapping',action='store_true',help='仅在已校准当前手柄轴/按键方向后用于 real')
    args=parser.parse_args()
    if args.trace_can_timing and args.mode != 'real':
        parser.error('--trace-can-timing 仅用于实机关节反馈诊断')
    if args.list_devices:
        devices, error = EvdevInput(load_input_profile()).devices(args.device)
        for device in devices:
            print(f"{device['path']}  {device['name']}  {device['connection']}  {device['vendor']:04x}:{device['product']:04x}")
        if error:
            print(error, file=sys.stderr)
        return 0 if devices else 1
    if args.mode in ('sim','real') and args.input_source is None:
        args.input_source='evdev' if args.mode=='real' or args.device else 'fixture'
    if args.mode in ('sim', 'real') and args.device and args.input_source != 'evdev':
        parser.error('--device 指定实体手柄，请使用 --input-source evdev')
    if args.rviz is None:
        args.rviz = args.mode == 'sim'
    if args.mode in ('demo','input'):
        from PyQt5 import QtWidgets
        from scripts.tools.gamepad_control.app import GamepadWindow
        adapter=None
        app=QtWidgets.QApplication(sys.argv[:1])
        try:
            if args.mode=='input':
                adapter=EvdevInput(load_input_profile(), display_only=True)
                adapter.start(args.device)
            window=GamepadWindow(args.mode,input_adapter=adapter,device_selector=args.device)
            return _exec_window(app, window)
        finally:
            if adapter is not None:
                adapter.stop()
    try:
        return _run_stack(args,parser)
    except (RuntimeError,ImportError,FileNotFoundError) as exc:
        parser.error(str(exc))


if __name__=='__main__': raise SystemExit(main())
