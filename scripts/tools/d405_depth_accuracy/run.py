"""Compare selected ArUco marker corners from D405 and RGB PnP with probe references."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import unicodedata
import time

import numpy as np
import yaml

from scripts.tools.handeye_calibration.quality import checked_transform

from .geometry import CORNERS, METHODS, Detector
from .quality import reference_geometry, reanalyze
from .report import RunReport, probe_statistics


TOOL = Path(__file__).resolve().parent
ROOT = TOOL.parents[2]
FEEDBACK_END_FRAME = 'tcp_link'


def mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError(f'{name} 必须为键值映射')
    return value


def yaml_mapping(path):
    return mapping(yaml.safe_load(path.read_text(encoding='utf-8-sig')), path.name)


def positive(value, name):
    if type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
        raise ValueError(f'{name} 必须填写正的有限数')
    return float(value)


def vector(value, length, name):
    if not isinstance(value, list) or len(value) != length or any(type(x) not in (int, float) for x in value):
        raise ValueError(f'{name} 需要 {length} 个数值')
    result = np.asarray(value, dtype=float)
    if not np.isfinite(result).all():
        raise ValueError(f'{name} 含无效数值')
    return result


def read_config(path, reference_path):
    config = yaml_mapping(path)
    reference = yaml_mapping(reference_path)
    for filename, data in ((path, config), (reference_path, reference)):
        marker_id = data.get('marker_id')
        if type(marker_id) is not int or marker_id < 0:
            raise ValueError(f'{filename} 的 marker_id 须填写非负整数')
    if reference['marker_id'] != config['marker_id']:
        raise ValueError(f"目标板 ID {config['marker_id']} 与参考点文件的 ID {reference['marker_id']} 不一致；"
                         "请通过 --reference 选择该目标板的实测四角文件")
    if reference.get('units') != 'mm' or not isinstance(reference.get('frame_id'), str) or not reference['frame_id']:
        raise ValueError('参考坐标需填写基座 frame_id，单位填写 mm')
    corners = mapping(reference.get('corners'), 'corners')
    if set(corners) != set(CORNERS):
        raise ValueError('参考点必须包含 TL、TR、BR、BL 四角')
    reference_mm = np.stack([vector(corners[corner], 3, corner) for corner in CORNERS])
    if len(np.unique(reference_mm, axis=0)) != 4:
        raise ValueError('四个参考角点必须是不同的 XYZ')
    dictionary = config.get('dictionary')
    if not isinstance(dictionary, str) or not dictionary.startswith('DICT_'):
        raise ValueError('dictionary 须填写生成目标标记时使用的 OpenCV ArUco 字典名')
    for key in ('camera_namespace', 'robot_pose_topic'):
        if not isinstance(config.get(key), str) or not config[key].startswith('/') or config[key].endswith('/'):
            raise ValueError(f'{key} 须填写绝对 ROS 路径')
    for key in ('marker_size_mm', 'capture_timeout_s', 'display_hz', 'max_rgb_depth_skew_ms',
                'max_pose_gap_ms', 'input_wait_ms', 'pnp_max_reprojection_px'):
        positive(config.get(key), key)
    if config['max_pose_gap_ms'] > 1000 or config['max_rgb_depth_skew_ms'] > config['input_wait_ms']:
        raise ValueError('位姿插值最大间隔须 ≤ 1000 ms，RGB-D 时间差须 ≤ 等待时限')
    if type(config.get('capture_frames')) is not int or config['capture_frames'] < 1:
        raise ValueError('capture_frames 须填写正整数')
    depth = mapping(config.get('depth'), 'depth')
    for key in ('min_mm', 'max_mm', 'inlier_threshold_mm', 'min_inlier_ratio', 'min_span_fraction'):
        positive(depth.get(key), f'depth.{key}')
    depth.setdefault('method', 'local')
    positive(depth.setdefault('local_max_iqr_mm', 10.0), 'depth.local_max_iqr_mm')
    depth.setdefault('temporal_frames', 5)
    if type(depth['temporal_frames']) is not int or not 1 <= depth['temporal_frames'] <= 7:
        raise ValueError('depth.temporal_frames 须为 1 至 7 的整数')
    depth.setdefault('block_max_threshold_mm', max(3.0, depth['inlier_threshold_mm']))
    depth.setdefault('block_max_mad_mm', 6.0)
    positive(depth.setdefault('stereo_baseline_mm', 18.0), 'depth.stereo_baseline_mm')
    alpha = positive(depth.setdefault('spatial_alpha', .6), 'depth.spatial_alpha')
    delta = depth.setdefault('spatial_delta', 8)
    iterations = depth.setdefault('spatial_iterations', 2)
    if not (.25 <= alpha <= 1 and type(delta) is int and 1 <= delta <= 50
            and type(iterations) is int and 1 <= iterations <= 5):
        raise ValueError('视差滤波参数范围：alpha 0.25～1，delta 整数 1～50，iterations 整数 1～5')
    if depth['method'] not in ('legacy', 'blocks', 'local', 'local_plane', 'disparity_spatial'):
        raise ValueError('depth.method 请填写 local_plane、local、disparity_spatial、blocks 或 legacy')
    positive(depth['block_max_mad_mm'], 'depth.block_max_mad_mm')
    if positive(depth['block_max_threshold_mm'], 'depth.block_max_threshold_mm') < depth['inlier_threshold_mm']:
        raise ValueError('分块残差上限必须大于或等于基础阈值')
    inset = depth.get('inset_fraction')
    if (depth['min_mm'] >= depth['max_mm'] or depth['min_inlier_ratio'] > 1 or depth['min_span_fraction'] > 1
            or type(inset) not in (int, float) or not 0 <= inset < 1):
        raise ValueError('depth 的量程、比例或内缩配置无效')
    for key, minimum in (('pixel_stride', 1), ('min_inliers', 3)):
        if type(depth.get(key)) is not int or depth[key] < minimum:
            raise ValueError(f'depth.{key} 须填写不小于 {minimum} 的整数')
    if 'scale_m_per_unit' not in depth:
        raise ValueError('depth.scale_m_per_unit 缺失，可填写 null 使用 ROS 标准单位')
    if depth['scale_m_per_unit'] is not None:
        positive(depth['scale_m_per_unit'], 'depth.scale_m_per_unit')
    reference['geometry'] = reference_geometry(reference_mm, config['marker_size_mm'])
    return config, reference, reference_mm


def read_handeye(directory, base_frame):
    directory = directory.resolve()
    session_bytes = (directory / 'session.json').read_bytes()
    matrix_bytes = (directory / 'T_end_camera.json').read_bytes()
    session = mapping(json.loads(session_bytes), 'session.json')
    end_frame, camera_frame = session.get('end_frame'), session.get('camera_frame')
    if (session.get('mode') != 'eye_in_hand' or session.get('base_frame') != base_frame
            or end_frame != FEEDBACK_END_FRAME
            or not isinstance(camera_frame, str) or not camera_frame.endswith('_optical_frame')
            or session.get('transform') != f'{end_frame}_T_{camera_frame}'):
        raise ValueError(f'手眼标定应为 eye_in_hand，使用 {base_frame}、{FEEDBACK_END_FRAME} '
                         '与彩色光学系，并记录末端_T_相机方向')
    end_from_camera = checked_transform(json.loads(matrix_bytes))
    return dict(directory=str(directory), base_frame=base_frame, camera_frame=camera_frame,
                end_frame=end_frame,
                matrix_sha256=hashlib.sha256(matrix_bytes).hexdigest(),
                session_sha256=hashlib.sha256(session_bytes).hexdigest(),
                end_T_camera=end_from_camera)


@contextmanager
def terminal_keys():
    import select
    import termios
    import tty

    fd = sys.stdin.fileno()
    previous = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)

        def read():
            return os.read(fd, 64).decode(errors='ignore').lower() if select.select([fd], [], [], 0)[0] else ''

        yield read
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


@contextmanager
def terminal_screen():
    interactive = sys.stdout.isatty() and os.environ.get('TERM') != 'dumb'
    previous = []
    size = None

    def render(lines):
        nonlocal previous, size
        if not interactive:
            print('\n'.join(lines), flush=True)
            return
        current_size = shutil.get_terminal_size()
        visible = []
        for line in lines[:current_size.lines]:
            width = 0
            for index, char in enumerate(line):
                width += 2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
                if width >= current_size.columns:
                    line = line[:index]
                    break
            visible.append(line)
        updates = []
        for row in range(min(current_size.lines, max(len(previous), len(visible)))):
            line = visible[row] if row < len(visible) else ''
            if current_size != size or row >= len(previous) or previous[row] != line:
                updates.append(f'\033[{row + 1};1H{line}\033[K')
        if updates:
            sys.stdout.write(''.join(updates))
            sys.stdout.flush()
        previous, size = visible, current_size

    try:
        if interactive:
            print('\033[?1049h\033[?25l', end='', flush=True)
        yield render
    finally:
        if interactive:
            print('\033[?25h\033[?1049l', end='', flush=True)


def display(report, frame, message, render, stale=False):
    def xyz(point):
        return ' '.join(f'{item:6.1f}' for item in point)

    try:
        output_label = str(report.directory.relative_to(ROOT))
    except ValueError:
        output_label = str(report.directory)
    lines = [
        f'ArUco {report.metadata["config"]["marker_id"]} | {report.metadata["reference"]["frame_id"]} | mm   [s:采一组  q/Ctrl+C:退出]',
        f'输出: {output_label}',
    ]
    lines.extend(message.splitlines())
    lines.append(f'第 {report.group} 组  {len(report.frames)} / {report.capture_frames} 帧'
                 if report.started_at is not None else '')
    if report.started_at is not None:
        lines.append(report.storage_status())
    if frame is None:
        lines.append('等待 RGB 图像。请核对相机话题和 ROS Domain。')
    else:
        depth, pnp = (frame.estimates[method] for method in METHODS)
        state = '已暂停，以下为上一帧' if stale else '状态'
        lines.append(f'{state}: D405 {depth.status}  |  PnP {pnp.status}')
        lines.append('')
        lines.append('角点 | 基座误差 D405 / PnP | 相机系 D405-PnP (dZ / 3D)')
        xyz_lines = ['角点 |     测针参考 XYZ     |       D405 XYZ       |       PnP XYZ']
        for index, corner in enumerate(CORNERS):
            reference = report.reference_mm[index]
            columns, errors = [], []
            for estimate in (depth, pnp):
                if not estimate.valid(index):
                    columns.append(f'{"--":^20}')
                    errors.append('   --')
                else:
                    point = estimate.points_m[index] * 1000
                    columns.append(xyz(point))
                    errors.append(f'{np.linalg.norm(point - reference):5.2f}')
            if depth.valid_camera(index) and pnp.valid_camera(index):
                cam_diff = (depth.camera_points_m[index] - pnp.camera_points_m[index]) * 1000
                cam_col = f'{cam_diff[2]:+6.2f} / {np.linalg.norm(cam_diff):5.2f}'
            else:
                cam_col = '    -- /    --'
            lines.append(f' {corner:<2}  |   {errors[0]} / {errors[1]}   |   {cam_col}')
            xyz_lines.append(f' {corner:<2}  | {xyz(reference)} | {columns[0]} | {columns[1]}')
        lines.append('')
        lines.extend(xyz_lines)
    render(lines)


def preview(config, calibration, detector, report_metadata, reference_mm, show_window=True):
    import threading
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

    from .observer import Observer

    rclpy.init(args=[])
    node, report, window, executor, spin_thread = None, None, None, None, None
    try:
        report = RunReport(ROOT / 'outputs' / TOOL.name, report_metadata, reference_mm,
                           config['capture_frames'], config['capture_timeout_s'])
        node = Observer(config, calibration, detector, report)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, name='d405_ros_spin', daemon=True)
        spin_thread.start()
        if show_window:
            try:
                from .window import LiveWindow
                window = LiveWindow.open(config['marker_id'])
            except ImportError as error:
                print(f'预览组件加载失败，使用终端显示：{error}', file=sys.stderr)
        last_display, received, frame, message = 0.0, 0.0, None, ''
        with terminal_keys() as read_keys, terminal_screen() as render:
            while rclpy.ok():
                keys = read_keys() + (window.poll() if window else '')
                if 'q' in keys:
                    break
                if 's' in keys:
                    message = report.start()
                measurement = node.next_frame()
                if measurement is not None:
                    frame, received = measurement
                    message = report.record(frame, received, node.raw_pair) or message
                    if window:
                        window.draw(node.last_rgb, frame, report)
                else:
                    time.sleep(0.005)
                message = report.check_timeout() or message
                now = time.monotonic()
                if now - last_display >= 1 / config['display_hz']:
                    if window:
                        window.status(report, frame, message, received_at=received if frame is not None else None)
                    display(report, frame, message, render, stale=now - received >= 0.5)
                    last_display = now
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if executor is not None:
                executor.shutdown(timeout_sec=1.0)
            if spin_thread is not None:
                spin_thread.join(timeout=1.0)
            if report is not None:
                if node is not None:
                    report.metadata['preview_depth_status_counts'] = dict(node.depth_status_counts)
                    report.metadata['preview_depth_fused_frames'] = node.depth_fused_count
                report.close()
                print(f'结果目录：{report.directory}', flush=True)
        finally:
            if window:
                window.close()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--reanalyze', type=Path, help='只读重算历史 corners.csv')
    source.add_argument('--replay', type=Path, help='离线对比该会话的原始深度帧')
    source.add_argument('--handeye-dir', type=Path, help='本次手眼标定结果目录')
    parser.add_argument('--config', type=Path, default=TOOL / 'config/experiment.yaml')
    parser.add_argument('--reference', type=Path, default=TOOL / 'config/reference_points.yaml')
    parser.add_argument('--sdk-filtered-input', action='store_true', help='输入已由相机驱动做视差空间滤波，仅提取角点')
    parser.add_argument('--no-preview', action='store_true', help='仅使用终端')
    parser.add_argument('--check', action='store_true', help='离线核对输入及 OpenCV ArUco 依赖')
    args = parser.parse_args()
    try:
        if args.reanalyze:
            directory = ROOT / 'outputs' / TOOL.name / 'analysis'
            directory.mkdir(parents=True, exist_ok=True)
            out = directory / f'{args.reanalyze.name}_{time.time_ns()}.csv'
            reanalyze(args.reanalyze, out)
            print(out)
            return
        if args.replay:
            from .replay import compare
            compare(args.replay)
            return
        config, reference, reference_mm = read_config(args.config, args.reference)
        for warning in reference['geometry']['warnings']:
            print('参考点质量提醒 · ' + warning, file=sys.stderr)
        if args.sdk_filtered_input:
            config['depth']['method'] = 'sdk_spatial_input'
        elif config['depth']['method'] == 'disparity_spatial':
            from .rs_spatial import kernel
            kernel()
        calibration = read_handeye(args.handeye_dir, reference['frame_id'])
        probe = probe_statistics(args.reference.with_name('probe_samples.csv'), reference_mm)

        if args.check:
            print(json.dumps(dict(geometry=reference['geometry'], probe=probe), ensure_ascii=False))
        import cv2

        detector = Detector(cv2, config['dictionary'], config['marker_id'])
        if args.check:
            print(f'输入检查通过  |  ArUco {config["marker_id"]}  |  {config["dictionary"]}  |  {config["marker_size_mm"]:g} mm')
            print(f'基座 {reference["frame_id"]}，彩色光学系 {calibration["camera_frame"]}')
            print(f'手眼标定：{calibration["directory"]}')
            print(f'T_end_camera（将彩色光学系中的点转换到 {calibration["end_frame"]}）')
            print(calibration['end_T_camera'])
            return
        if not sys.stdin.isatty():
            raise ValueError('请在 Ubuntu 的交互终端中运行，以使用 s / q 采集或退出')
        saved_calibration = {key: value.tolist() if isinstance(value, np.ndarray) else value
                             for key, value in calibration.items()}
        metadata = dict(schema_version=2, config=config, reference=reference,
                        reference_file=str(args.reference.resolve()), probe_repeatability=probe,
                        handeye=saved_calibration, opencv_version=cv2.__version__,
                        ros_domain_id=os.environ.get('ROS_DOMAIN_ID'))
        preview(config, calibration, detector, metadata, reference_mm, not args.no_preview)
    except (AttributeError, ImportError, KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.exit(2, f'd405_depth_accuracy: {error}\n')


if __name__ == '__main__':
    main()
