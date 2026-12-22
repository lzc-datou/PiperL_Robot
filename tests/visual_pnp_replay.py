"""Offline re-detection of 60 mm squares from archived D405 images. No ROS."""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from scripts.task.common.aruco import Board, Camera
from scripts.task.visual_servo.aruco import SquareDetector, aruco_settings


def camera(stream):
    return Camera(stream['width'], stream['height'], np.asarray(stream['k']), np.asarray(stream['d']))


def scatter(values):
    values = np.asarray(values)
    delta = np.linalg.norm(values-values.mean(axis=0), axis=1)
    return dict(rms=np.sqrt(np.mean(delta**2)), p95=np.percentile(delta, 95), peak=delta.max())


def optical_residuals(boards):
    """Remove the mean per static view. Preserve centre/normal covariance."""
    center = np.array([b.center for b in boards])
    normal = np.array([b.normal for b in boards])
    axis = normal.mean(axis=0)
    axis /= np.linalg.norm(axis)
    turns = np.cross(axis, normal)
    norm = np.linalg.norm(turns, axis=1)
    turns *= (np.arctan2(norm, normal @ axis)/np.maximum(norm, 1e-12))[:, None]
    return np.column_stack((center-center.mean(0), turns))


def compare(directory, trace=None):
    session = yaml.safe_load((directory/'run.yaml').read_text())
    config = session['config']
    if config['marker_size_mm'] != 60 or config['dictionary'] != 'DICT_ARUCO_ORIGINAL':
        raise ValueError('该回放仅支持 60 mm 原始字典码')
    tag = config['marker_id']
    options = aruco_settings(dict(aruco=dict(dictionary=config['dictionary'], marker_size_m=.060)))
    color, dc = (camera(session['camera_streams'][name]) for name in ('color', 'depth'))
    extrinsic = np.asarray(session['depth_input']['color_T_depth'])
    ec = np.asarray(session['handeye']['end_T_camera'])
    reference = session['reference']
    if reference['marker_id'] != tag or reference['units'] != 'mm' or reference['frame_id'] != 'base_link':
        raise ValueError('参考角点单位、坐标系或编号不匹配')
    ref = np.array([reference['corners'][key] for key in ('TL', 'TR', 'BR', 'BL')])
    result = dict(session=directory.name, marker_id=tag, handeye=Path(session['handeye']['directory']).name,
                  probe_center_mm=ref.mean(0).tolist(),
                  probe_edges_mm=np.linalg.norm(np.roll(ref, -1, axis=0)-ref, axis=1).tolist(), groups={})
    residuals = []
    for group in sorted((directory/'raw').glob('group_*')):
        methods = {'depth': SquareDetector(options, fit_edges=True),
                   'subpix': SquareDetector(options, pnp_solver='ippe_lm'),
                   'iterative': SquareDetector(options, fit_edges=True, pnp_solver='iterative'),
                   'ippe_lm': SquareDetector(options, fit_edges=True, pnp_solver='ippe_lm')}
        pairs = {k: [] for k in methods}
        optical = {k: [] for k in methods}
        costs = {k: [] for k in methods}
        files = sorted(group.glob('*.npz'))
        for i, path in enumerate(files):
            with np.load(path, allow_pickle=False) as data:
                if (str(data['rgb_encoding']) != 'rgb8' or ('depth' in data and
                        (str(data['depth_encoding']) != '16UC1' or data['depth_layout'][3] != 0))):
                    raise ValueError('回放图像格式不支持')
                gray = cv2.cvtColor(data['rgb'].reshape(color.height, color.width, 3), cv2.COLOR_RGB2GRAY)
                depth = (data['depth'].view('<u2').reshape(dc.height, dc.width).astype(np.float32)
                         * session['depth_input']['scale_m_per_unit']) if 'depth' in data else None
                be = data['base_T_end']
                bc = be @ ec if be.shape == (4, 4) else None
                stamp = float(data['rgb_stamp_ns'])*1e-9
            # Rotate execution order so no method always sees a cold frame.
            names = list(methods)
            j = i % len(names)
            for name in names[j:]+names[:j]:
                if name == 'depth' and depth is None:
                    continue
                start = time.perf_counter_ns()
                args = (depth, dc, extrinsic) if name == 'depth' else ()
                _, valid = methods[name].detect(gray, color, stamp, *args)
                costs[name].append((time.perf_counter_ns()-start)*1e-6)
                if tag in valid and isinstance(valid[tag][0], Board):
                    optical[name].append(valid[tag][0])
                    if bc is not None:
                        pairs[name].append(valid[tag][0].in_frame(bc))
        metrics = {}
        for name, boards in pairs.items():
            row = metrics[name] = dict(frames=len(files), valid=len(optical[name]), with_fk=len(boards),
                                       detect_ms_p50_p95=np.percentile(costs[name], [50, 95]).tolist())
            if optical[name]:
                raw = np.array([b.center for b in optical[name]])*1000
                directions = np.array([b.normal for b in optical[name]])
                row['mean_range_mm'] = float(np.linalg.norm(raw, axis=1).mean())
                row['camera_center_scatter_mm'] = scatter(raw)
                row['camera_workpoint_scatter_mm'] = scatter(raw+150*directions)
                mean = directions.mean(0)
                angles = np.arccos(np.clip(directions @ (mean/np.linalg.norm(mean)), -1., 1.))
                row['camera_normal_rms_deg'] = float(np.rad2deg(np.sqrt(np.mean(angles**2))))
                if name != 'depth':
                    row['reprojection_px_p50_p95'] = np.percentile(
                        [b.reprojection_px for b in optical[name]], [50, 95]).tolist()
            if not boards:
                continue
            centers = np.array([b.center for b in boards])*1000
            normals = np.array([b.normal for b in boards])
            work = centers+150*normals
            corners = np.array([b.corners for b in boards])*1000
            row.update(center_scatter_mm=scatter(centers), workpoint_scatter_mm=scatter(work),
                       base_center_mean_mm=centers.mean(0).tolist(),
                       center_vs_probe_mm=float(np.linalg.norm(centers.mean(0)-ref.mean(0))),
                       workpoint_mean_mm=work.mean(0).tolist(),
                       mean_normal=normals.mean(0).tolist(),
                       normal_rms_deg=float(np.rad2deg(2*np.arcsin(scatter(normals)['rms']/2))),
                       corner_vs_probe_rms_mm=float(np.sqrt(np.mean(np.sum((corners-ref)**2, axis=2)))))
        result['groups'][group.name] = metrics
        if trace is not None:
            if len(optical['ippe_lm']) != len(files) or len(files) < 30:
                raise ValueError('生成残差表需要完整的静止观测')
            residuals.append(optical_residuals(optical['ippe_lm']))
    if not result['groups']:
        raise ValueError('没有原始图像')
    metrics = list(result['groups'].values())
    if len(metrics) == 2:
        result['between_group_center_mm'] = {
            key: float(np.linalg.norm(np.subtract(*(m[key]['base_center_mean_mm'] for m in metrics))))
            for key in metrics[0] if all('base_center_mean_mm' in m[key] for m in metrics)}
    if trace is not None:
        np.savetxt(trace, np.vstack(residuals), delimiter=',', fmt='%.9g',
                   header='dx_m,dy_m,dz_m,rx_rad,ry_rad,rz_rad')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--trace', type=Path, help='写出逐组去均值后的彩色 PnP 残差')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    print(json.dumps(compare(args.session, args.trace), indent=2, allow_nan=False))
