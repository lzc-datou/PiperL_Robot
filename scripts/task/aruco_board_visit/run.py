#!/usr/bin/env python3
"""Start the four-ArUco visit task with the existing isolated Servo launcher."""
import argparse
from importlib import import_module
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.piperl.robot_model import PASSIVE_EFFECTORS
from scripts.task.aruco_board_visit.configuration import DEFAULT, prepare


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER-L ArUco 多点模拟采摘')
    parser.add_argument('--mode', choices=('sim', 'real'), default='sim')
    parser.add_argument('--config', type=Path, default=DEFAULT)
    parser.add_argument('--effector-type', choices=PASSIVE_EFFECTORS, help='覆盖四板任务的末端类型')
    parser.add_argument('--preview', action='store_true', help='只预览，关闭任务运动入口')
    parser.add_argument('--velocity-servo', action='store_true', help='使用共享 MIT 速度控制和关节 jerk 限制')
    parser.add_argument('--no-rviz', action='store_true', help='用于仿真集成验证')
    args = parser.parse_args(argv)
    if args.mode == 'real' and args.no_rviz:
        parser.error('实机任务需要 RViz 操作面板')
    try:
        visit = prepare(args.config, args.mode, args.preview, velocity_servo=args.velocity_servo)
        from scripts.task.aruco_board_visit.perception import Detector
        Detector(visit[0])
        if args.mode == 'real':
            messages = import_module('realsense2_camera_msgs.msg')
            for message in ('Extrinsics', 'Metadata'):
                getattr(messages, message)
    except (AttributeError, ImportError, OSError, TypeError, ValueError) as exc:
        parser.error(f'检查任务配置、OpenCV ArUco 与手眼标定工作区：{exc}')
    from scripts.task.servo_tracking.run import main as servo_launch
    command = ['--mode', args.mode]
    if args.effector_type is not None:
        command.extend(['--effector-type', args.effector_type])
    if args.no_rviz:
        command.append('--no-rviz')
    return servo_launch(command, visit=visit)


if __name__ == '__main__':
    raise SystemExit(main())
