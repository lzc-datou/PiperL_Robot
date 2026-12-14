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
from scripts.task.visual_servo.geometry import DEFAULT, calibration, settings, validate_real_predictive, validate_control_mode, uses_joint_qp


def load_camera_messages(parser):
    if find_spec('realsense2_camera_msgs') is not None:
        return
    setup = ROOT/'.deps/handeye_ws/install/local_setup.bash'
    if not setup.is_file():
        parser.error('实机图像检测需要手眼工具环境中的 realsense2_camera_msgs')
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
    parser.add_argument('--mode', choices=('sim', 'observe', 'real', 'live-sim', 'chessboard-detector'), default='sim')
    parser.add_argument('--config', type=Path, default=DEFAULT)
    parser.add_argument('--effector-type', choices=PASSIVE_EFFECTORS, help='覆盖伺服配置中的末端类型')
    parser.add_argument('--tcp-file', type=Path, help='工作 TCP 的标定 profile.yaml，覆盖配置中的 tcp_file')
    parser.add_argument('--handeye-dir', type=Path, help='手眼结果目录，或工具 results 下的会话名称')
    parser.add_argument('--sim-input', choices=('pose', 'image'), default=None)
    parser.add_argument('--observe-target', choices=('chessboard', 'aruco'), help='只读预览的识别对象')
    parser.add_argument('--linear-acceleration-mps2', type=float,
                        help='本次视觉跟踪的平动加速度上限，单位 m/s²，同时记录逐拍指令')
    parser.add_argument('--predictive', action='store_true', help='预测前馈、分量制动和分层逆解')
    parser.add_argument('--velocity-servo', action='store_true', help='使用视觉任务的 MIT 增益与速度预设')
    parser.add_argument('--no-rviz', action='store_true', help='用于模拟验收')
    parser.add_argument('--record-trial', action='store_true', help='记录闭环对照数据，沿用当前运动配置')
    parser.add_argument('--trial-trajectory', choices=('low', 'medium', 'high', 'freehand150', 'freehand180'),
                        help='专用 A 试验，使用确定性基座轨迹替换相机，点击开始后运行六周期')
    parser.add_argument('--trial-axis', choices=('x', 'y', 'z'), help='A 试验轴，默认 y')
    parser.add_argument('--trial-zero-feedforward', action='store_true', help='A 试验固定零前馈')
    parser.add_argument('--trial-braking-delay', type=float, choices=(0., .16), help='A 试验制动前瞻秒数')
    parser.add_argument('--freehand-session', type=Path, help='仿真专用自由摆板源记录目录')
    parser.add_argument('--trial-linear-cap-mm-s', type=int, choices=(150, 180),
                        help='仅记录型中心跟踪对照，50%% 倍率下的有效平移速度上限')
    parser.add_argument('--camera-joints-rad', type=float, nargs=6, metavar='RAD',
                        help='实景预演时真实机械臂固定不动的六轴实测角度，J1 至 J6')
    args = parser.parse_args()
    if args.predictive and args.mode not in ('sim', 'real'):
        parser.error('--predictive 仅用于 sim 或 real 视觉跟踪')
    if args.predictive and (not args.velocity_servo or args.trial_trajectory):
        parser.error('--predictive 需要 --velocity-servo 和连续视觉工作点观测')
    live = args.mode == 'live-sim'
    if live != (args.camera_joints_rad is not None):
        parser.error('实景预演需通过 --camera-joints-rad 指定相机所在实物臂的当前六轴角度')
    if live:
        from math import isfinite
        if not all(isfinite(q) for q in args.camera_joints_rad):
            parser.error('--camera-joints-rad 需要六个有限数值')
    if live and args.trial_trajectory:
        parser.error('实景预演使用真实 D405 观测')

    if args.trial_linear_cap_mm_s and (not args.record_trial or args.trial_trajectory):
        parser.error('实测速度对照需 --record-trial 和正常相机输入')
    freehand = args.trial_trajectory in ('freehand150', 'freehand180')
    if bool(args.freehand_session) != freehand or freehand and (
            args.mode != 'sim' or args.trial_axis not in (None, 'y') or args.trial_zero_feedforward):
        parser.error('自由摆板回放仅用于 sim、基座 Y 轴与正常前馈，须指定源记录')
    if not args.trial_trajectory and (args.trial_axis or args.trial_zero_feedforward or args.trial_braking_delay is not None):
        parser.error('试验参数需要显式 --trial-trajectory')
    if args.record_trial and args.mode not in ('real', 'sim', 'live-sim'):
        parser.error('--record-trial 仅适用于跟踪任务')
    if args.trial_trajectory and (args.mode not in ('real', 'sim', 'live-sim') or args.sim_input):
        parser.error('轨迹试验仅支持独立 sim / real 输入')
    try:
        cfg = settings(args.config)
        if args.mode == 'sim' and not args.trial_trajectory:
            from scripts.task.visual_servo.sim_trajectory import scenario_name
            print(f'模拟板自动轨迹 {scenario_name(cfg)}', flush=True)
        if 'sim_replay' in cfg and (args.mode != 'sim' or args.sim_input != 'image' or
                                    not args.handeye_dir or args.effector_type != 'd405_connector'):
            parser.error('sim_replay 需要 sim、image、d405_connector 和 --handeye-dir')
        if args.linear_acceleration_mps2 is not None:
            import math
            if args.mode not in ('sim', 'real', 'live-sim') or not (math.isfinite(args.linear_acceleration_mps2)
                                                        and args.linear_acceleration_mps2 > 0):
                parser.error('--linear-acceleration-mps2 仅接受跟踪模式下的有限正数')
        tcp_file = str(args.tcp_file.expanduser().resolve()) if args.tcp_file else cfg.get('tcp_file')
        if args.tcp_file and args.mode not in ('real', 'sim', 'live-sim'):
            parser.error('--tcp-file 用于实机或仿真跟踪')
        validate_control_mode(cfg, args.mode, args.predictive)
        if args.predictive and cfg.get('workpoint_feedforward'):
            parser.error('--predictive 需要连续视觉工作点观测')
        if args.predictive and args.mode == 'real':
            validate_real_predictive(cfg, args.effector_type, tcp_file)
        elif tcp_file and args.mode in ('real', 'sim', 'live-sim'):
            from scripts.tools.tcp_calibration.session import profile_from_file
            profile_from_file(tcp_file)
        if args.mode == 'sim' and args.effector_type == 'd405_connector' and not args.trial_trajectory:
            print('D405 纯仿真采用驱动零位。'+('指定的标定档案将覆盖模型前端圆孔工作点。' if tcp_file else
                                     '默认跟踪工具口中心，显式配置的 TCP 优先。'), flush=True)
        aruco = aruco_settings(cfg, sim=args.mode == 'sim')
        if args.mode != 'sim' and args.sim_input:
            parser.error('--sim-input 只用于仿真')
        if args.mode == 'real' and args.no_rviz:
            parser.error('实机跟踪要求 RViz 面板在线')
        if args.observe_target and args.mode != 'observe':
            parser.error('--observe-target 只用于只读预览')
        if args.mode == 'chessboard-detector':
            load_camera_messages(parser)
            from scripts.task.visual_servo.aruco_detector import run
            return run(cfg, chess=True)
        if args.mode == 'observe':
            if (args.observe_target or cfg['target']) == 'aruco':
                if aruco[0] is None:
                    parser.error('请填写视觉任务配置中的 aruco.dictionary')
                load_camera_messages(parser)
                from scripts.task.visual_servo.aruco_detector import run
                return run(cfg, observe=True)
            from scripts.task.visual_servo.observe import run
            return run(cfg, args.handeye_dir)
        _, _, calibration_info = calibration(cfg, args.handeye_dir, sim=args.mode == 'sim')
        if args.mode == 'real':
            from scripts.task.visual_servo.clock_health import preflight
            warning = preflight()
            if warning:
                print(warning, file=sys.stderr, flush=True)
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
    if (args.mode == 'real' or live) and aruco[0] is not None and not args.trial_trajectory:
        load_camera_messages(parser)
    if uses_joint_qp(cfg):
        print(f"视觉跟踪 {args.mode} · joint_qp · 曝光预测 · 初始倍率 {cfg['default_speed_scale']:.0%}", flush=True)
        # Avoid a BLAS pool per ROS process for tiny six-axis problems.
        for var in ('MKL_NUM_THREADS', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
            os.environ.setdefault(var, '1')
    from scripts.task.servo_tracking.run import main as launch_stack
    launch_args = ['--mode', 'sim' if live else args.mode, '--config', cfg['servo_config']]
    if args.predictive:
        launch_args.append('--predictive')
    if args.velocity_servo:
        if args.trial_braking_delay is not None:
            parser.error('--trial-braking-delay 仅适用于 DirectPBVS')
        velocity_config = Path(__file__).resolve().parent/'config/control_velocity.yaml'
        if 'sim_velocity_config' in cfg:
            if args.mode != 'sim' or args.sim_input != 'image' or 'sim_replay' not in cfg:
                parser.error('对照试验速度配置仅适用于实机特性图像仿真')
            velocity_config = Path(cfg['sim_velocity_config']).resolve()
        launch_args.extend(['--control-config', str(velocity_config)])
    if args.effector_type is not None:
        launch_args.extend(['--effector-type', args.effector_type])
    if args.no_rviz:
        launch_args.append('--no-rviz')
    visual = dict(visual_config=str(args.config.resolve()), sim_input=args.sim_input or 'pose')
    if live:
        import json
        visual['live_camera_joints'] = json.dumps(args.camera_joints_rad, allow_nan=False)
    if args.trial_linear_cap_mm_s:
        visual['trial_linear_cap_mm_s'] = str(args.trial_linear_cap_mm_s)
    if args.record_trial:
        visual['visual_record_trial'] = 'true'
    if args.trial_trajectory:
        visual.update(trial_trajectory=args.trial_trajectory, trial_axis=args.trial_axis or 'y',
                      trial_zero_feedforward=str(args.trial_zero_feedforward).lower())
        if args.trial_braking_delay is not None:
            visual['trial_braking_delay'] = args.trial_braking_delay
    if args.freehand_session:
        visual['freehand_session'] = str(args.freehand_session.resolve())
    if tcp_file:
        visual['visual_tcp_file'] = tcp_file
    if args.linear_acceleration_mps2 is not None:
        visual['visual_linear_acceleration'] = args.linear_acceleration_mps2
    if args.mode == 'real' or args.handeye_dir:
        visual['handeye_dir'] = calibration_info['directory']
    return launch_stack(launch_args, visual=visual)


if __name__ == '__main__':
    raise SystemExit(main())
