"""Launch the isolated simulation, the camera-only preview or the official robot stack."""
import argparse
from importlib.util import find_spec
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.piperl.robot_model import PASSIVE_EFFECTORS
from scripts.task.visual_servo.aruco import aruco_settings
from scripts.task.visual_servo.geometry import DEFAULT, calibration, settings


def load_camera_messages(parser):
    if find_spec('realsense2_camera_msgs') is not None:
        return
    setup = ROOT/'.deps/handeye_ws/install/local_setup.bash'
    if not setup.is_file():
        parser.error('实机 ArUco 需要手眼工具环境中的 realsense2_camera_msgs')
    # Keep the camera launch and the Servo stack in the caller's ROS domain.
    # Source the existing camera message installation in the new process.
    command = ('source "$1" || exit $?\n'
               'shift\n'
               '"$1" -c "from realsense2_camera_msgs.msg import Metadata" || exit $?\n'
               'exec "$@"')
    os.execv('/bin/bash', ['bash', '-c', command, 'visual_servo', str(setup),
                          sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]])


def main():
    parser = argparse.ArgumentParser(description='PiPER-L 棋盘格与 ArUco 视觉伺服')
    parser.add_argument('--mode', choices=('sim', 'observe', 'real'), default='sim')
    parser.add_argument('--config', type=Path, default=DEFAULT)
    parser.add_argument('--effector-type', choices=PASSIVE_EFFECTORS, help='覆盖伺服配置中的末端类型')
    parser.add_argument('--handeye-dir', type=Path, help='手眼结果目录，或工具 results 下的会话名称')
    parser.add_argument('--sim-input', choices=('pose', 'image'), default=None)
    parser.add_argument('--observe-target', choices=('chessboard', 'aruco'), help='只读预览的识别对象')
    parser.add_argument('--no-rviz', action='store_true', help='用于模拟验收')
    args = parser.parse_args()
    try:
        cfg = settings(args.config)
        aruco = aruco_settings(cfg, sim=args.mode == 'sim')
        if args.mode != 'sim' and args.sim_input:
            parser.error('--sim-input 只用于仿真')
        if args.mode == 'real' and args.no_rviz:
            parser.error('实机跟踪要求 RViz 面板在线')
        if args.observe_target and args.mode != 'observe':
            parser.error('--observe-target 只用于只读预览')
        if args.mode == 'observe':
            if args.observe_target == 'aruco':
                if aruco[0] is None:
                    parser.error('请填写视觉任务配置中的 aruco.dictionary')
                load_camera_messages(parser)
                from scripts.task.visual_servo.aruco_detector import run
                return run(cfg, observe=True)
            from scripts.task.visual_servo.observe import run
            return run(cfg, args.handeye_dir)
        _, _, calibration_info = calibration(cfg, args.handeye_dir, sim=args.mode == 'sim')
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
    if args.mode == 'real' and aruco[0] is not None:
        load_camera_messages(parser)
    from scripts.task.servo_tracking.run import main as launch_stack
    launch_args = ['--mode', args.mode, '--config', cfg['servo_config']]
    if args.effector_type is not None:
        launch_args.extend(['--effector-type', args.effector_type])
    if args.no_rviz:
        launch_args.append('--no-rviz')
    visual = dict(visual_config=str(args.config.resolve()), sim_input=args.sim_input or 'pose')
    if args.mode == 'real':
        visual['handeye_dir'] = calibration_info['directory']
    return launch_stack(launch_args, visual=visual)


if __name__ == '__main__':
    raise SystemExit(main())
