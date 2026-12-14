"""Write per-corner samples, per-group statistics and reproducible run metadata."""

from concurrent.futures import ThreadPoolExecutor
import csv
import shutil
from datetime import datetime
from pathlib import Path
import time

import numpy as np
import yaml

from .geometry import CORNERS, METHODS
from .quality import error_stats, frame_quality

MIB = 1024**2
MAX_RAW_FRAMES = 8
MAX_RAW_BYTES = 64 * MIB
FREE_RESERVE = 64 * MIB


QUALITY_FIELDS = (
    'depth_points', 'depth_inliers', 'depth_inlier_ratio', 'depth_plane_rms_mm',
    'depth_span_fraction', 'depth_blocks', 'depth_inlier_blocks', 'depth_block_inlier_ratio',
    'depth_valid_corners', 'depth_source_frames', 'depth_single_status', 'depth_threshold_mm', 'depth_center_z_mm', 'depth_processing_ms', 'pnp_candidates', 'pnp_reprojection_rms_px', 'pnp_second_rms_px',
)
AXES = ('x', 'y', 'z')
DETAIL_FIELDS = (
    'group', 'sample', 'rgb_stamp_ns', 'depth_stamp_ns', 'depth_skew_ms', 'pose_gap_ms',
    'corner', 'u_px', 'v_px', *(f'ref_{axis}_mm' for axis in AXES),
    *(field for method in METHODS for field in (
        f'{method}_status', *(f'{method}_{axis}_mm' for axis in AXES),
        *(f'{method}_delta_{axis}_mm' for axis in AXES), f'{method}_error_mm',
    )), 'depth_vs_pnp_z_mm', 'depth_vs_pnp_3d_mm', *QUALITY_FIELDS,
)
SUMMARY_FIELDS = (
    'group', 'group_status', 'corner', 'method', 'population', 'frames', 'valid_frames',
    'valid_fraction', *(f'mean_delta_{axis}_mm' for axis in AXES),
    'error_rmse_mm', 'error_p95_mm', 'jitter_rms_mm',
    'error_mean_mm', 'error_median_mm', 'error_std_mm', 'error_max_mm', 'camera_valid_frames',
    'group_quality', 'depth_all', 'pnp_all', 'paired_all',
    *(f'camera_{key}' for key in error_stats([[0, 0, 0]])),
    'vs_pnp_frames', 'vs_pnp_z_bias_mm', 'vs_pnp_z_rmse_mm', 'vs_pnp_3d_rmse_mm',
)


def probe_statistics(path, reference_mm):
    path = Path(path)
    if not path.exists():
        return {}
    grouped = {corner: [] for corner in CORNERS}
    line_numbers = {corner: [] for corner in CORNERS}
    with path.open(encoding='utf-8-sig', newline='') as file:
        rows = csv.DictReader(file)
        if not rows.fieldnames or not {'corner', 'sample', 'x_mm', 'y_mm', 'z_mm'} <= set(rows.fieldnames):
            raise ValueError(f'{path.name} 缺少触测列')
        for row in rows:
            point = np.array([float(row[f'{axis}_mm']) for axis in AXES])
            if row['corner'] not in grouped or not np.isfinite(point).all():
                raise ValueError(f'{path.name}:{rows.line_num} 的角点编号或坐标无效')
            grouped[row['corner']].append(point)
            line_numbers[row['corner']].append(rows.line_num)
    result = {}
    for index, (corner, points) in enumerate(grouped.items()):
        if points:
            points = np.asarray(points)
            mean = np.mean(points, axis=0)
            jitter = np.sqrt(np.mean(np.sum((points - mean) ** 2, axis=1)))
            radii = np.linalg.norm(points - np.median(points, axis=0), axis=1)
            med = np.median(radii)
            threshold = med + 3 * 1.4826 * np.median(abs(radii - med))
            result[corner] = dict(std_xyz_mm=points.std(axis=0).tolist() if len(points) > 1 else None,
                                  suspect_rows=[line_numbers[corner][i] for i in np.flatnonzero(radii > threshold + 1e-8)]
                                  if len(points) >= 4 else [],
                                  samples=len(points), mean_xyz_mm=mean.tolist(),
                                  mean_minus_reference_xyz_mm=(mean - reference_mm[index]).tolist(),
                                  jitter_rms_mm=float(jitter) if len(points) > 1 else None)
    return result


def detail_rows(frame, reference_mm, group, sample):
    common = dict(group=group, sample=sample, rgb_stamp_ns=frame.rgb_stamp_ns,
                  depth_stamp_ns=frame.depth_stamp_ns, pose_gap_ms=frame.pose_gap_ms)
    if frame.depth_stamp_ns is not None:
        common['depth_skew_ms'] = (frame.depth_stamp_ns - frame.rgb_stamp_ns) / 1e6
    for estimate in frame.estimates.values():
        common.update(estimate.metrics)
    for index, corner in enumerate(CORNERS):
        reference = reference_mm[index]
        row = dict(common, corner=corner)
        row.update(zip((f'ref_{axis}_mm' for axis in AXES), reference))
        if frame.pixels is not None:
            row['u_px'], row['v_px'] = frame.pixels[index]
        for method, estimate in frame.estimates.items():
            row[f'{method}_status'] = (estimate.corner_status[index] if estimate.corner_status and
                                       estimate.status in ('ok', 'local_partial', 'local_invalid') else estimate.status)
            if estimate.valid(index):
                point_mm = estimate.points_m[index] * 1000
                delta = point_mm - reference
                row.update(zip((f'{method}_{axis}_mm' for axis in AXES), point_mm))
                row.update(zip((f'{method}_delta_{axis}_mm' for axis in AXES), delta))
                row[f'{method}_error_mm'] = np.linalg.norm(delta)
        depth_est, pnp_est = frame.estimates.get('depth'), frame.estimates.get('pnp')
        if (depth_est is not None and pnp_est is not None
                and depth_est.valid_camera(index) and pnp_est.valid_camera(index)):
            cam_diff_mm = (depth_est.camera_points_m[index] - pnp_est.camera_points_m[index]) * 1000
            row['depth_vs_pnp_z_mm'] = float(cam_diff_mm[2])
            row['depth_vs_pnp_3d_mm'] = float(np.linalg.norm(cam_diff_mm))
        yield row


def summarize(group, status, frames, reference_mm, quality=None):
    quality = quality or frame_quality(frames)
    complete = {k: quality['counts'][k] for k in ('depth_all', 'pnp_all', 'paired_all')}
    for index, corner in enumerate(CORNERS):
        for method in METHODS:
            for population in ('all', 'paired'):
                positions, camera_errors = [], []
                for frame in frames:
                    estimate = frame.estimates[method]
                    if not estimate.valid(index):
                        continue
                    if population == 'paired' and any(not e.valid(index) for e in frame.estimates.values()):
                        continue
                    positions.append(estimate.points_m[index] * 1000)
                    if frame.camera_reference_mm is not None and estimate.valid_camera(index):
                        camera_errors.append(estimate.camera_points_m[index] * 1000 - frame.camera_reference_mm[index])
                count = len(positions)
                row = dict(group=group, group_status=status, corner=corner, method=method,
                           population=population, frames=len(frames), valid_frames=count,
                           group_quality=quality['quality'], camera_valid_frames=len(camera_errors), **complete,
                           valid_fraction=count / len(frames) if frames else None)
                if count:
                    positions = np.asarray(positions)
                    deltas = positions - reference_mm[index]
                    row.update(zip((f'mean_delta_{axis}_mm' for axis in AXES), np.mean(deltas, axis=0)))
                    stats = error_stats(deltas)
                    row.update({'error_' + key: value for key, value in stats.items() if not key.startswith('bias_')})
                    row.update({'camera_' + key: value for key, value in error_stats(camera_errors).items()})
                if count > 1:
                    residuals = positions - np.mean(positions, axis=0)
                    row['jitter_rms_mm'] = np.sqrt(np.mean(np.sum(residuals ** 2, axis=1)))
                if method == 'depth':
                    cam_diffs = []
                    for frame in frames:
                        d_est, p_est = frame.estimates['depth'], frame.estimates['pnp']
                        if not (d_est.valid_camera(index) and p_est.valid_camera(index)):
                            continue
                        if population == 'paired' and not (d_est.valid(index) and p_est.valid(index)):
                            continue
                        cam_diffs.append((d_est.camera_points_m[index] - p_est.camera_points_m[index]) * 1000)
                    row['vs_pnp_frames'] = len(cam_diffs)
                    if cam_diffs:
                        cam_diffs = np.asarray(cam_diffs)
                        z_diffs = cam_diffs[:, 2]
                        row['vs_pnp_z_bias_mm'] = float(np.mean(z_diffs))
                        row['vs_pnp_z_rmse_mm'] = float(np.sqrt(np.mean(z_diffs ** 2)))
                        row['vs_pnp_3d_rmse_mm'] = float(np.sqrt(np.mean(np.sum(cam_diffs ** 2, axis=1))))
                yield row


class RunReport:
    def __init__(self, root, metadata, reference_mm, capture_frames, timeout_s):
        now = datetime.now().astimezone()
        self.directory = Path(root) / (now.strftime('%Y%m%d_%H%M%S_%f') + f"_id{metadata['config']['marker_id']}")
        self.directory.mkdir(parents=True, exist_ok=False)
        self.reference_mm = reference_mm
        self.capture_frames = capture_frames
        self.timeout_s = timeout_s
        self.metadata = dict(metadata, started_at=now.isoformat(), camera_streams={}, groups=[])
        self.frames = []
        self.started_at = None
        self.annotation_saved = False
        self._raw_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='d405_raw')
        self._raw_futures = []
        self.raw_pending_bytes = 0
        self.free_bytes = None
        self.raw_errors = []
        self.raw_saved = 0
        self.details_file = (self.directory / 'corners.csv').open('w', newline='', encoding='utf-8-sig')
        self.details = csv.DictWriter(self.details_file, fieldnames=DETAIL_FIELDS)
        self.details.writeheader()
        self.details_file.flush()
        with (self.directory / 'summary.csv').open('w', newline='', encoding='utf-8-sig') as file:
            csv.DictWriter(file, fieldnames=SUMMARY_FIELDS).writeheader()
        self.write_metadata()

    @property
    def group(self):
        return len(self.metadata['groups']) + 1

    def write_metadata(self):
        path = self.directory / 'run.yaml'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(yaml.safe_dump(self.metadata, allow_unicode=True, sort_keys=False), encoding='utf-8')
        temporary.replace(path)

    def set_camera_stream(self, name, camera):
        self.metadata['camera_streams'][name] = camera
        self.write_metadata()

    def start(self):
        if self.started_at is not None:
            return '当前组正在采集'
        self.started_at = time.monotonic()
        return f'开始采集第 {self.group} 组'

    def record(self, frame, received_at, raw_pair=None):
        if self.started_at is None or received_at < self.started_at:
            return None
        if time.monotonic() - self.started_at > self.timeout_s:
            return self.finish('timeout')
        if raw_pair is not None:
            self._flush_raw(wait=False)
            if self.raw_errors:
                return self.finish('storage_error')
            try:
                self.save_raw(frame, raw_pair)
            except OSError as exc:
                self.raw_errors.append(str(exc))
            if self.raw_errors:
                return self.finish('storage_error')
        self.frames.append(frame)
        self.details.writerows(detail_rows(frame, self.reference_mm, self.group, len(self.frames)))
        self.details_file.flush()
        if len(self.frames) >= self.capture_frames:
            return self.finish('complete')
        return None

    def storage_status(self):
        free = f'{self.free_bytes / MIB:.0f} MiB' if self.free_bytes is not None else '未检查'
        return (f'写盘队列 {len(self._raw_futures)}/{MAX_RAW_FRAMES} 帧 · {self.raw_pending_bytes / MIB:.1f} MiB'
                f' · 可用 {free} · 失败 {len(self.raw_errors)}')

    def save_raw(self, frame, raw_pair):
        rgb, depth, pose = raw_pair
        if len(self._raw_futures) >= MAX_RAW_FRAMES:
            raise OSError('原始帧写入积压达到 8 帧，本组提前结束')
        size = sum(memoryview(msg.data).nbytes for msg in (rgb, depth) if msg is not None)
        if self.raw_pending_bytes + size > MAX_RAW_BYTES:
            raise OSError('待写原始图像超过 64 MiB，本组提前结束')
        self.free_bytes = shutil.disk_usage(self.directory).free
        if self.free_bytes < self.raw_pending_bytes + size + FREE_RESERVE:
            raise OSError('原始帧存储空间不足')
        data = dict(depth_processed='depth_processing_ms' in frame.estimates['depth'].metrics,
                    rgb_stamp_ns=frame.rgb_stamp_ns, depth_stamp_ns=frame.depth_stamp_ns or 0,
                    base_T_end=pose.copy() if pose is not None else np.empty((0, 0)),
                    pixels=frame.pixels.copy() if frame.pixels is not None else np.empty((0, 2)))
        for name, msg in (('rgb', rgb), ('depth', depth)):
            if msg is not None:
                data.update({name: np.frombuffer(msg.data, dtype=np.uint8).copy(),
                             name + '_layout': [msg.height, msg.width, msg.step, msg.is_bigendian],
                             name + '_encoding': msg.encoding, name + '_frame': msg.header.frame_id})
        directory = self.directory / 'raw' / f'group_{self.group:03d}'
        path = directory / f'{len(self.frames) + 1:04d}.npz'
        future = self._raw_writer.submit(self._write_npz, directory, path, data)
        self._raw_futures.append((future, size))
        self.raw_pending_bytes += size

    @staticmethod
    def _write_npz(directory, path, data):
        directory.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix('.tmp')
        try:
            with temporary.open('wb') as output:
                np.savez(output, **data)
            temporary.replace(path)
        except OSError:
            temporary.unlink(missing_ok=True)
            raise

    def _flush_raw(self, wait=True):
        while self._raw_futures and (wait or self._raw_futures[0][0].done()):
            future, size = self._raw_futures.pop(0)
            self.raw_pending_bytes -= size
            try:
                future.result()
                self.raw_saved += 1
            except Exception as exc:
                self.raw_errors.append(str(exc))

    def check_timeout(self):
        if self.started_at is not None and time.monotonic() - self.started_at > self.timeout_s:
            return self.finish('timeout')
        return None

    def finish(self, status):
        if self.started_at is None:
            return None
        self._flush_raw()
        count, group = len(self.frames), self.group
        if self.raw_errors:
            status = 'storage_error'
        quality = frame_quality(self.frames)
        with (self.directory / 'summary.csv').open('a', newline='', encoding='utf-8') as file:
            writer = csv.DictWriter(file, fieldnames=SUMMARY_FIELDS)
            writer.writerows(summarize(group, status, self.frames, self.reference_mm, quality))
        stamps = [frame.rgb_stamp_ns for frame in self.frames if frame.rgb_stamp_ns > 0]
        intervals = np.diff(stamps)
        intervals = intervals[intervals > 0]
        stream_fps = float(1e9 / np.median(intervals)) if len(intervals) else None
        self.metadata['groups'].append(dict(group=group, status=status, frames=count,
                                            observed_rgb_fps=stream_fps, raw_saved=self.raw_saved,
                                            write_errors=self.raw_errors, **quality))
        self.raw_errors = []
        self.raw_saved = 0
        self.write_metadata()
        self.frames.clear()
        self.started_at = None
        counts = quality['counts']
        label = {'no_measurements': '无可用测量', 'no_depth': '无有效基座深度',
                 'partial': '未取得四角同时配对', 'paired': '存在四角配对'}[quality['quality']]
        if quality.get('motion_warning'):
            label += ' · 组内位姿变化较大'
        lines = [f'第 {group} 组 {count}/{self.capture_frames} 帧（{status}） · {label}']
        if status == 'storage_error':
            info = self.metadata['groups'][-1]
            lines.append(f"存储不完整 · 保存 {info['raw_saved']} 帧 · 失败 {len(info['write_errors'])} · "
                         + info['write_errors'][0])
        corners = '/'.join(str(counts['paired_' + name]) for name in CORNERS)
        lines.append(f"基座四角 D405 {counts['depth_all']} · PnP {counts['pnp_all']} · 同帧配对 {counts['paired_all']}"
                     f" · TL/TR/BR/BL 配对 {corners}")
        rejected = quality['rejected']
        if rejected:
            main = max(rejected, key=rejected.get)
            lines.append(f"主要拒绝 {main} × {rejected[main]} · 相机系至少一角有效 D405 {counts['depth_camera']}"
                         f" · PnP {counts['pnp_camera']}")
        return '\n'.join(lines)

    def close(self):
        try:
            self.finish('interrupted')
            self._flush_raw()
            self.metadata['ended_at'] = datetime.now().astimezone().isoformat()
            self.write_metadata()
        finally:
            self._raw_writer.shutdown(wait=True)
            self.details_file.close()
