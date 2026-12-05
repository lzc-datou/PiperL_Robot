"""Compare depth estimators on identical archived frames, without ROS topics."""
import csv
from pathlib import Path
from types import SimpleNamespace
import time

import cv2
import numpy as np
import yaml

from .geometry import (CORNERS, DepthHistory, depth_grid_rays, estimate_image,
                       marker_corners, pnp_estimate, transform_points)


def camera(meta):
    return SimpleNamespace(width=meta['width'], height=meta['height'], frame=meta['frame_id'],
                           k=np.asarray(meta['k']), d=np.asarray(meta['d']))


def compare(directory, handeye_override=None):
    directory = Path(directory)
    paths = sorted(directory.glob('raw/group_*/*.npz'))
    if not paths:
        raise ValueError('会话没有原始 RGB-D 采样，无法回放')
    meta = yaml.safe_load((directory / 'run.yaml').read_text())
    settings = dict(meta['config']['depth'])
    settings.setdefault('temporal_frames', 5)
    settings.setdefault('local_max_iqr_mm', 10.0)
    reference = np.array([meta['reference']['corners'][corner] for corner in CORNERS])
    end_T_camera = np.asarray(handeye_override if handeye_override is not None else meta['handeye']['end_T_camera'], dtype=float)
    streams = meta['camera_streams']
    depth = camera(streams['depth']) if 'depth' in streams else None
    grid = depth_grid_rays(cv2, depth, 1).reshape(depth.height, depth.width, 3) if depth else None
    color = camera(streams['color']) if 'color' in streams else None
    m_corners = marker_corners(meta['config']['marker_size_mm'] / 1000)
    pnp_max_rms = meta['config'].get('pnp_max_reprojection_px', 1.0)
    source = meta.get('depth_input', {})
    sdk_input = settings.get('method') == 'sdk_spatial_input'
    methods = ('sdk_spatial_input',) if sdk_input else ('raw_pixel', 'legacy', 'blocks', 'local', 'local_plane', 'disparity_spatial')
    results = {}
    histories = {method: DepthHistory() for method in methods}
    last_group = None
    for path in paths:
        if path.parent != last_group:
            for hist in histories.values():
                hist.frames.clear()
            last_group = path.parent
        with np.load(path, allow_pickle=False) as sample:
            pnp = None
            if color and sample['pixels'].shape == (4, 2) and np.isfinite(sample['pixels']).all():
                try:
                    pnp = pnp_estimate(cv2, sample['pixels'], color, m_corners, pnp_max_rms)
                except cv2.error:
                    pnp = None
            for method in methods:
                errors, axial_errors, vs_pnp_diffs, times = results.setdefault(
                    (path.parent.name, method), ([], [], [], []))
                errors.append(np.full((4, 3), np.nan))
                axial_errors.append(np.full(4, np.nan))
                vs_pnp_diffs.append(np.full((4, 3), np.nan))
                if not (depth and color and source and sample['depth_processed'] and 'depth' in sample and sample['pixels'].shape == (4, 2)
                        and str(sample['depth_frame']) == depth.frame
                        and str(sample['depth_encoding']) == source['encoding']):
                    histories[method].frames.clear()
                    continue
                h, w, step, big = map(int, sample['depth_layout'])
                if (h, w) != (depth.height, depth.width):
                    continue
                dtype = np.dtype({'16UC1': 'u2', '32FC1': 'f4'}[source['encoding']]).newbyteorder('>' if big else '<')
                if step < w * dtype.itemsize or sample['depth'].size < h * step:
                    continue
                raw = np.ndarray((h, w), dtype=dtype, buffer=sample['depth'], strides=(step, dtype.itemsize))
                started = time.perf_counter()
                stamp = int(sample['rgb_stamp_ns'])
                pose = sample['base_T_end']
                result = estimate_image(cv2, sample['pixels'], color, depth, raw, source['scale_m_per_unit'],
                                        np.array(source['color_T_depth']), grid, settings,
                                        np.random.default_rng(stamp), method, histories[method], stamp,
                                        pose if pose.shape == (4, 4) else None)
                times.append((time.perf_counter() - started) * 1000)
                if result.points_m is not None and pnp is not None and pnp.points_m is not None:
                    vs_pnp_diffs[-1] = (result.points_m - pnp.points_m) * 1000
                if result.points_m is not None and pose.shape == (4, 4):
                    base_T_camera = pose @ end_T_camera
                    points = transform_points(base_T_camera, result.points_m) * 1000
                    reference_camera = transform_points(np.linalg.inv(base_T_camera), reference / 1000)
                    axial_errors[-1] = 1000 * (result.points_m[:, 2] - reference_camera[:, 2])
                    errors[-1] = points - reference
    destination = directory / 'replay_comparison.csv'
    temporary = destination.with_suffix('.tmp')
    with temporary.open('w', newline='', encoding='utf-8-sig') as out:
        writer = csv.writer(out)
        writer.writerow(['group', 'method', 'corner', 'frames', 'valid_frames', 'valid_fraction', 'rmse_mm',
                         'paired_method', 'paired_frames', 'paired_rmse_mm', 'jitter_rms_mm',
                         'processing_median_ms', 'optical_z_rmse_mm', 'optical_z_bias_mm',
                         'paired_z_bias_mm', 'paired_z_rmse_mm', 'paired_jitter_mm',
                         'vs_pnp_frames', 'vs_pnp_z_bias_mm', 'vs_pnp_z_rmse_mm', 'vs_pnp_3d_rmse_mm'])
        for (group, method), (errors, axial_errors, vs_pnp_diffs, times) in results.items():
            paired_method = {'raw_pixel': 'local_plane', 'legacy': 'blocks', 'blocks': 'local_plane',
                             'local': 'local_plane', 'local_plane': 'local',
                             'disparity_spatial': 'local_plane'}.get(method, '')
            other = np.asarray(results[group, paired_method][0]) if paired_method else np.full_like(errors, np.nan)
            errors, axial_errors, vs_pnp_diffs = np.asarray(errors), np.asarray(axial_errors), np.asarray(vs_pnp_diffs)
            print(f'{group} {method}: {np.isfinite(errors).all(axis=(1, 2)).sum()}/{len(errors)} 帧四角有效')
            for i, corner in enumerate(CORNERS):
                available = np.isfinite(errors[:, i]).all(axis=1)
                valid = errors[available, i]
                z = axial_errors[available, i]
                common = available & np.isfinite(other[:, i]).all(axis=1)
                pair = errors[common, i]
                pair_z = axial_errors[common, i]
                pnp_ok = np.isfinite(vs_pnp_diffs[:, i]).all(axis=1)
                pnp_d = vs_pnp_diffs[pnp_ok, i]
                def rms(values):
                    return np.sqrt(np.mean(np.sum(values ** 2, axis=1))) if len(values) else ''
                writer.writerow([group, method, corner, len(errors), len(valid), len(valid) / len(errors),
                                 rms(valid), paired_method, len(pair), rms(pair),
                                 rms(valid - valid.mean(axis=0)) if len(valid) > 1 else '',
                                 np.median(times) if times else '', np.sqrt(np.mean(z**2)) if len(z) else '',
                                 np.mean(z) if len(z) else '', np.mean(pair_z) if len(pair_z) else '',
                                 np.sqrt(np.mean(pair_z ** 2)) if len(pair_z) else '',
                                 rms(pair - pair.mean(axis=0)) if len(pair) > 1 else '',
                                 len(pnp_d), np.mean(pnp_d[:, 2]) if len(pnp_d) else '',
                                 np.sqrt(np.mean(pnp_d[:, 2] ** 2)) if len(pnp_d) else '',
                                 rms(pnp_d)])
    temporary.replace(destination)
    print(destination)
