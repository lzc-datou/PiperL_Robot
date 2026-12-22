"""S0-S2 static jasmine visits, 10 mm surface standoff, two-second dwell."""

import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np

from scripts.task.common.run_logger import RunLog
from scripts.task.common.runtime import Runtime
from scripts.task.common.schema import load_scene

from .camera.configuration import transport
from .motion import MockClient, joint, segment, settings_for_arm
from .paths import OUTPUT, ROOT

HERE = Path(__file__).parent


def simulate(args, log):
    transport('sim')
    c = MockClient(settings_for_arm())
    rt = Runtime(c, ROOT, log.directory)
    try:
        rt.acquire()
        time.sleep(1.1)
        if c.node.count_publishers('/joint_states') or rt.names() & {
            'agx_arm_ctrl_single_node',
            'controller_manager',
            'move_group',
        }:
            raise RuntimeError('simulation domain busy')
        os.environ['PYTHONPATH'] = str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', '')
        command = ['ros2', 'launch', str(HERE / 'mock.launch.py')]
        if args.replay:
            from scripts.task.common.schema import JOINTS

            q = json.loads((args.replay / 'origin.json').read_text())['q']
            if len(q) != 6 or not np.isfinite(q).all():
                raise ValueError('回放观察位无效')
            log.write('observation.yaml', dict(initial_positions=dict(zip(JOINTS, q))))
            command = ['env', 'JASMINE_MOCK_INITIAL=' + str(log.directory / 'observation.yaml'), *command]
        proc = rt.spawn('mock', command)
        for _ in range(150):
            if c.planning.service_is_ready() and c.feedback.sample:
                break
            if proc.poll() is not None:
                raise RuntimeError('mock launch failed')
            time.sleep(0.1)
        c.connect_model(3)
        if 'mock_components/GenericSystem' not in c.urdf:
            raise RuntimeError('mock model required')
        scene = load_scene(HERE / 'config/scene.yaml', 'base_link')
        q = c.stable().q
        print('O', q, flush=True)
        if args.baseline:
            for name, delta in [('fixed', 0.05), ('O', 0)]:
                segment(c, log, scene, joint(name, np.array(q) + [delta, 0, 0, 0, 0, 0]), True)
            log.write('summary.json', dict(mode='mock', baseline=True, returned=c.stable(q).q))
        else:
            from .visit import visit

            if args.rviz:
                from .preview import configure_display

                rt.start_rviz(customize=configure_display, simulated=True)
                rt.wait_for_display()
            visit(args, c, scene, log)
            if args.rviz:
                if not c.targets.get_subscription_count():
                    raise RuntimeError('RViz 未订阅茉莉花标记')
                print('RViz 已订阅轨迹和花苞标记', flush=True)
                input('仿真预览完成，回车关闭。')
    finally:
        if 'proc' in locals() and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                pass
        try:
            rt.close()
        finally:
            c.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='mode', required=True)
    subs.add_parser('clock', help='只读时钟预检，不连接相机和机械臂')
    sim = subs.add_parser('sim')
    group = sim.add_mutually_exclusive_group()
    group.add_argument('--baseline', action='store_true')
    group.add_argument('--preview', action='store_true')
    sim.add_argument('--rviz', action='store_true', help='显示隔离仿真预览，回车关闭')
    sim.add_argument('--replay', type=Path, help='只在 sim --preview 回放实测 O.json 与观察位')
    sim.add_argument('--empty-first', action='store_true', help='先模拟两轮无花画面')
    sim.add_argument('--wide', action='store_true', help='在原观察区域之外布置较远的偏侧花苞')
    sim.add_argument('--dense', action='store_true', help='模拟相隔 11.5 mm 的相邻花苞')
    sim.add_argument('--count', type=int, choices=range(1, 6), default=4)
    real = subs.add_parser(
        'real', allow_abbrev=False, help='默认仅预览，--execute 审核整批轨迹后按一次 Y 自动逐颗往返'
    )
    real.add_argument('--execute', action='store_true')
    for sub in (real, sim):
        sub.add_argument(
            '--soft-buds',
            action='store_true',
            help='柔性花苞实验：允许末端连接件与本批花苞包络相交，可能碰动花枝',
        )
    view_parser = subs.add_parser('view', help='只启动相机和识别窗口')
    view_parser.add_argument('--seconds', type=int, help='限时采集并输出统计，默认持续运行')
    view_parser.add_argument('--headless', action='store_true', help='配合 --seconds 无窗口自检')
    for sub in [
        real,
        view_parser,
        subs.add_parser('check', help='只读配置校验，不启动 ROS 或设备'),
    ]:
        sub.add_argument('--scene', type=Path, default=HERE / 'config/scene.yaml')
        sub.add_argument(
            '--handeye-dir', default='20261214_182620_929847', help='手眼标定会话，默认 %(default)s'
        )
        sub.add_argument('--serial', default='')
        sub.add_argument('--tcp-file', type=Path)
    args = parser.parse_args()
    if args.mode == 'sim' and args.dense and (args.baseline or args.wide or args.replay):
        parser.error('--dense 仅用于独立的密集花苞仿真')
    if args.mode == 'sim' and args.baseline and args.soft_buds:
        parser.error('--baseline 不适用 --soft-buds')
    if args.mode == 'sim' and args.wide and (args.baseline or args.replay):
        parser.error('--wide 仅用于渲染花苞仿真')
    if args.mode == 'sim' and args.rviz and not args.preview:
        parser.error('--rviz 仅用于 sim --preview')
    if args.mode == 'sim' and args.replay and (not args.preview or args.empty_first):
        parser.error('--replay 仅用于 sim --preview，不能同时使用 --empty-first')
    if args.mode == 'view' and (
        (args.seconds is not None and args.seconds <= 0) or (args.headless and not args.seconds)
    ):
        parser.error('无窗口测试需指定 --seconds 正整数')
    if args.mode == 'clock':
        from scripts.task.visual_servo.clock_health import preflight

        try:
            issue = preflight()
        except ValueError as exc:
            issue = str(exc)
        if issue:
            raise SystemExit(f'时钟预检未通过。{issue}')
        print('本次时钟预检通过，未连接设备。')
        return
    if args.mode == 'check':
        from .live import check_config

        check_config(args)
        return
    log = RunLog(OUTPUT)
    print(log.directory, flush=True)
    os.environ['ROS_LOG_DIR'] = str(log.directory / 'ros')
    try:
        if args.mode == 'sim':
            simulate(args, log)
        elif args.mode == 'view':
            from .viewer import view

            view(args, log)
        else:
            from .live import physical

            physical(args, log)
    except BaseException as exc:
        log.write('failure.json', dict(mode=args.mode, success=False, reason=repr(exc)))
        raise


if __name__ == '__main__':
    main()
