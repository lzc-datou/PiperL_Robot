"""Observation-first startup. All commands stay gated until the individual reviewed segment."""

import os
import time
from pathlib import Path

from std_srvs.srv import SetBool

from scripts.piperl.deployment import load_driver_config
from scripts.task.common.schema import JOINTS
from scripts.tools.control_panel.core import list_interfaces
from scripts.tools.control_panel.core import ready as can_ready

from .paths import ROOT


def require_can():
    """Read link state only. Device feedback and motor enable are checked separately."""
    port = load_driver_config()['can_port']
    status = list_interfaces().get(port)
    if status is None:
        raise RuntimeError(f'未找到 CAN 接口 {port}，请检查 USB-CAN 连接和 config/baseline.json')
    up, bitrate, state = status[:3]
    if state == 'BUS-OFF':
        raise RuntimeError(f'{port} BUS-OFF，请先检查总线接线和终端电阻，停止控制程序后人工恢复')
    if not up:
        raise RuntimeError(f'{port} DOWN / {state}，请先在 CAN 控制面板选择 {port} 并点击「连接」')
    if not can_ready(status):
        raise RuntimeError(f'{port} 未就绪，当前 {bitrate} bit/s、{state}，要求 1 Mbps、ERROR-ACTIVE')


def aligned(q, expected, limit):
    if len(q) != 6 or len(expected) != 6 or not all(abs(a - b) <= limit for a, b in zip(q, expected)):
        raise RuntimeError('实测关节与保存的观察位或控制器输出不一致，停止本轮')


def set_forwarding(client, enabled):
    reply = client.call(client.gate, SetBool.Request(data=enabled), 3)
    if not reply.success:
        raise RuntimeError('驱动控制门拒绝切换 ' + reply.message)
    client.task_gate_closed = not enabled


def require_idle_graph(rt):
    names = rt.names()
    if (
        names
        & {'agx_arm_ctrl_single_node', 'move_group', 'controller_manager', 'control_gate', 'arm_controller'}
        or any(
            rt.client.node.count_publishers(t) for t in ('/feedback/joint_states', '/control/joint_states')
        )
        or rt.client.gate.service_is_ready()
    ):
        raise RuntimeError('已有驱动或控制进程，禁止接管。请先核实并退出旧控制栈。')


def driver_command():
    return [
        'bash',
        'scripts/piperl/start_driver.sh',
        'arm_type:=piper_l',
        'effector_type:=none',
        'auto_enable:=false',
        'control_enabled:=false',
        'fast_mode:=false',
    ]


def wait_ready(c, process, ready, *, stage='MoveIt', log_path=None):
    until = time.monotonic() + 30
    while not ready():
        c.tick()
        code = process.poll()
        if code is not None or time.monotonic() >= until:
            reason = '启动进程已退出' if code is not None else '等待就绪超过 30 秒'
            if log_path and log_path.is_file():
                output = log_path.read_text(errors='replace')
                if 'Device is DOWN' in output:
                    reason = 'CAN 接口处于 DOWN 状态，请在控制面板检查连接'
                elif 'Failed to get firmware version' in output:
                    reason = '无法读取机械臂固件版本，请检查供电、CAN 接线和反馈'
            raise RuntimeError(f'{stage} {reason}' + (f'。日志 {log_path}' if log_path else ''))
        time.sleep(0.05)


def record_origin(c, log):
    # Take the first stable, healthy physical feedback before starting ros2_control.
    sample = c.stable(timeout=6)
    log.write('observation.yaml', dict(initial_positions=dict(zip(JOINTS, sample.q, strict=True))))
    log.event('observation_saved', q=sample.q, stamp=sample.stamp)
    return sample.q


def start(rt, log, execute, *, camera_settings=None):
    c = rt.client
    rt.acquire()
    time.sleep(1.0)
    require_idle_graph(rt)
    if camera_settings is not None:
        from .frames import attach

        attach(c, camera_settings, log)
    driver = rt.spawn('closed_driver', driver_command())
    wait_ready(
        c,
        driver,
        lambda: c.gate.service_is_ready()
        and c.feedback.sample is not None
        and {'arm', 'motor'} <= c.feedback.diagnostics.keys(),
        stage='机械臂驱动',
        log_path=log.directory / 'closed_driver.log',
    )
    set_forwarding(c, False)
    c.driver_owned = True
    c.feedback_gid = c.feedback_identity()
    q = record_origin(c, log)
    c.observation = q
    c.hold_origin = True
    if c.node.count_publishers('/control/joint_states'):
        raise RuntimeError('启动前发现其他控制输出')
    mode = 'execute' if execute else 'preview'
    launch = rt.spawn(
        'planning',
        [
            'env',
            'PYTHONPATH=' + str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', ''),
            'JASMINE_OBSERVATION_FILE=' + str(log.directory / 'observation.yaml'),
            'JASMINE_PLANNING_MODE=' + mode,
            'ros2',
            'launch',
            str(Path(__file__).with_name('feedback.launch.py')),
        ],
    )
    wait_ready(
        c,
        launch,
        lambda: c.planning.service_is_ready() and (not execute or c.command_feedback.sample is not None),
        log_path=log.directory / 'planning.log',
    )
    c.connect()
    c.check_state(q)
    c.check_origin()
    if execute:
        c.check_output()
    elif c.node.count_publishers('/control/joint_states'):
        raise RuntimeError('预览检测到非预期控制输出')
    log.event('planning_ready', mode=mode, gate_closed=True, q=c.current().q)
    if not any('rviz' in name.lower() for name in rt.names()):
        from .preview import configure_display

        rt.start_rviz(customize=configure_display)
    rt.wait_for_display()
    if not c.targets.get_subscription_count():
        raise RuntimeError('RViz 未订阅 /multi_point/targets，请关闭旧 RViz 后重新预览')
    c.check_origin()
