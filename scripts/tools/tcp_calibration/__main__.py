"""Open the TCP calibration window or replay a saved session offline."""
import argparse
import json
from pathlib import Path
import sys

from .session import calculate, profile_from_file, read_session
from .solver import moveit_offset


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER-L 通用 TCP 标定')
    commands = parser.add_subparsers(dest='command')
    gui = commands.add_parser('gui', help='打开 Qt 标定窗口（默认）')
    gui.add_argument('--topic', help='实机关节反馈话题，默认自动发现唯一发布者')
    gui.add_argument('--offline', action='store_true', help='离线操作，不连接 ROS')
    gui.add_argument('--open', type=Path, help='打开现有的 session.yaml')
    solve = commands.add_parser('solve', help='离线复算会话并打印报告')
    solve.add_argument('file', type=Path)
    offset = commands.add_parser('offset', help='打印启动所需的六项偏移（米和弧度）')
    offset.add_argument('file', type=Path)
    arguments = list(sys.argv[1:] if argv is None else argv)
    if not arguments or arguments[0].startswith('--') and arguments[0] != '--help':
        arguments.insert(0, 'gui')
    args = parser.parse_args(arguments)
    try:
        if args.command == 'solve':
            print(json.dumps(calculate(read_session(args.file)), ensure_ascii=False, indent=2))
        elif args.command == 'offset':
            print(json.dumps(moveit_offset(profile_from_file(args.file))))
        elif args.command == 'gui':
            if args.topic and (not args.topic.startswith('/') or args.offline):
                parser.error('--topic 需为绝对话题名，适用于在线模式')
            from .app import run
            return run(topic=args.topic, offline=args.offline, path=args.open)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
