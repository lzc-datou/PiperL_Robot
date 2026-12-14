"""Independent reference geometry, measurement quality and read-only reanalysis."""
from collections import Counter
import csv
from pathlib import Path

import numpy as np

from .geometry import CORNERS, METHODS


def reference_geometry(points, side):
    """Only use the measured marker size to screen the probe reference."""
    points = np.asarray(points, dtype=float)
    if points.shape != (4, 3) or not np.isfinite(points).all():
        raise ValueError('参考点必须是四个有限的三维坐标')
    centered = points - points.mean(axis=0)
    _, s, vt = np.linalg.svd(centered, full_matrices=False)
    if s[1] < 1e-6:
        raise ValueError('参考点退化，无法拟合板面')
    xy = centered @ vt[:2].T
    edges = np.roll(xy, -1, axis=0) - xy
    adjacent = np.roll(edges, -1, axis=0)
    turns = edges[:, 0] * adjacent[:, 1] - edges[:, 1] * adjacent[:, 0]
    if not (np.all(turns > 1e-6) or np.all(turns < -1e-6)):
        raise ValueError('参考点自交、凹陷或退化，请核对 TL → TR → BR → BL 顺序')
    sides = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
    diagonals = np.linalg.norm(points[:2] - points[2:], axis=1)
    angles = np.rad2deg(np.arctan2(abs(turns), -np.sum(edges * adjacent, axis=1)))
    plane = np.abs(centered @ vt[-1])
    warnings = []
    for invalid, message in ((max(abs(sides - side)) > side * .02, '边长偏差超过 2%'),
                             (abs(diagonals[0] - diagonals[1]) > side * .02, '对角线差超过边长的 2%'),
                             (max(abs(angles - 90)) > 2., '夹角偏离直角超过 2°'),
                             (max(plane) > 1., '离面偏差超过 1 mm')):
        if invalid:
            warnings.append(message)
    return dict(sides_mm=sides.tolist(), diagonals_mm=diagonals.tolist(),
                angles_deg=np.roll(angles, 1).tolist(), plane_max_mm=float(max(plane)),
                plane_rms_mm=float(np.sqrt(np.mean(plane**2))), warnings=warnings)


def error_stats(deltas):
    if not len(deltas):
        return {}
    d = np.asarray(deltas)
    e = np.linalg.norm(d, axis=1)
    return dict(mean_mm=float(e.mean()), median_mm=float(np.median(e)),
                std_mm=float(e.std()), max_mm=float(e.max()), p95_mm=float(np.percentile(e, 95)),
                rmse_mm=float(np.sqrt(np.mean(e**2))),
                **dict(zip(('bias_x_mm', 'bias_y_mm', 'bias_z_mm'), d.mean(axis=0).tolist())))


def frame_quality(frames):
    counts = Counter(dict.fromkeys(('recognized', 'pose_valid', 'rgb_depth_pose', 'paired_all',
                                    *('paired_' + c for c in CORNERS),
                                    *(m + suffix for m in METHODS for suffix in ('_camera', '_any', '_all'))), 0))
    rejects = Counter()
    poses = []
    for frame in frames:
        counts['recognized'] += int(frame.pixels is not None)
        counts['pose_valid'] += int(frame.pose_valid)
        counts['rgb_depth_pose'] += int(frame.depth_stamp_ns is not None and frame.pose_valid)
        if frame.pose_valid and frame.feedback_pose is not None:
            poses.append(frame.feedback_pose)
        valid = []
        for key in METHODS:
            estimate = frame.estimates[key]
            good = [bool(estimate.valid(i)) for i in range(4)]
            counts[key + '_camera'] += int(any(estimate.valid_camera(i) for i in range(4)))
            counts[key + '_any'] += int(any(good))
            counts[key + '_all'] += int(all(good))
            if not all(good):
                rejects[key + '/' + estimate.status] += 1
            valid.append(good)
        paired = [all(pair) for pair in zip(*valid)]
        for name, ok in zip(CORNERS, paired):
            counts['paired_' + name] += int(ok)
        counts['paired_all'] += int(all(paired))
    quality = ('no_measurements' if not any(counts[k + '_any'] for k in METHODS) else
               'no_depth' if not counts['depth_any'] else
               'paired' if counts['paired_all'] else 'partial')
    result = dict(counts=dict(counts), rejected=dict(rejects), quality=quality)
    if len(poses) > 1:
        # Use the same limits as DepthHistory, but compare to the first valid pose in this group.
        transforms = np.asarray(poses)
        translation = transforms[:, :3, 3] - transforms[0, :3, 3]
        rotations = transforms[0, :3, :3].T @ transforms[:, :3, :3]
        cosine = (np.trace(rotations, axis1=1, axis2=2) - 1) / 2
        mm = float(np.max(np.linalg.norm(translation, axis=1)) * 1000)
        deg = float(np.rad2deg(np.arccos(np.clip(cosine.min(), -1., 1.))))
        result.update(pose_drift_mm=mm, pose_drift_deg=deg, motion_warning=mm > .5 or deg > .12)
    return result


def reanalyze(directory, output):
    """Recompute from archived corner errors without modifying the session."""
    groups = {}
    with (Path(directory) / 'corners.csv').open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            group, sample, corner = row['group'], row['sample'], row['corner']
            frame = groups.setdefault(group, {}).setdefault(sample, {})
            if not group or not sample or corner not in CORNERS or corner in frame:
                raise ValueError(f'corners.csv 第 {reader.line_num} 行样本编号或角点无效、重复')
            frame[corner] = [[float(row[f'{m}_delta_{a}_mm'] or 'nan') for a in 'xyz'] for m in METHODS]
    if not groups:
        raise ValueError('无历史角点记录')
    if any(len(frame) != 4 for samples in groups.values() for frame in samples.values()):
        raise ValueError('历史角点记录缺行，无法核对四角交集')
    fields = ['group', 'corner', 'method', 'population', 'frames', 'valid_frames', 'valid_ratio',
              'paired_all', *error_stats([[0., 0., 0.]])]
    with Path(output).open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for group, samples in groups.items():
            # [sample, corner, method, axis]. A valid corner can come from a different frame.
            data = np.array([[frame[c] for c in CORNERS] for frame in samples.values()])
            valid = np.isfinite(data).all(axis=3)
            paired = valid.all(axis=2)
            paired_all = int(paired.all(axis=1).sum())
            for index, corner in enumerate(CORNERS):
                for method, name in enumerate(METHODS):
                    for pop, keep in (('all', valid[:, index, method]), ('paired', paired[:, index])):
                        writer.writerow(dict(group=group, corner=corner, method=name, population=pop,
                                             frames=len(samples), valid_frames=int(keep.sum()),
                                             valid_ratio=keep.mean(), paired_all=paired_all,
                                             **error_stats(data[keep, index, method])))
