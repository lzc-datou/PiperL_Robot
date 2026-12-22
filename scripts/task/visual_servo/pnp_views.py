"""Cross-view repeatability from inactive, exposure-matched PnP logs. No ROS."""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def spread(x):
    mm = 1000.*np.linalg.norm(x-x.mean(0), axis=1)
    return dict(rms_mm=float(np.sqrt(np.mean(mm**2))), p95_mm=float(np.percentile(mm, 95)),
                peak_mm=float(mm.max()))


def directions(x):
    lengths = np.linalg.norm(x, axis=-1, keepdims=True)
    if not np.isfinite(lengths).all() or np.any(lengths < 1e-6):
        raise ValueError('法向无效或方向翻转')
    return x/lengths


def separation(a, b):
    return np.rad2deg(np.arccos(np.clip(np.sum(a*b, axis=-1), -1., 1.)))


def view(folder, count):
    info = json.loads((folder/'configuration.json').read_text())
    cfg = info['visual']
    if (info['mode'] not in ('sim', 'real') or cfg.get('pose_source') != 'rgb_pnp'
            or cfg['target'] != 'aruco' or cfg['distance_m'] != .15):
        raise ValueError('需要 150 mm 停距的单码 RGB PnP 日志')
    # First preview window only. Never select a quiet interval after seeing the result.
    rows = []
    with (folder/'tracking.jsonl').open() as log:
        for line in log:
            row = json.loads(line)
            if row.get('event') != 'trial_observation':
                continue
            if row['active'] is not False or (rows and row['generation'] != rows[0]['generation']):
                break
            rows.append(row)
            if len(rows) == count:
                break
    if len(rows) != count:
        raise ValueError(f'{folder.name} 开启跟踪前只有 {len(rows)} 帧，需要 {count} 帧')
    identity = rows[0]['target_id']
    if type(identity) is not int or any(r['target_id'] != identity or r['frame_id'] != 'base_link'
                                        or r['source_stamp'] != r['stamp'] for r in rows):
        raise ValueError('预览的目标 ID、基座坐标系或曝光时间不一致')

    def series(key, *shape):
        try:
            result = np.asarray([r[key] for r in rows], dtype=float)
        except (TypeError, ValueError, KeyError) as exc:
            raise ValueError(f'记录无效 {key}') from exc
        if result.shape != (count, *shape) or not np.isfinite(result).all():
            raise ValueError(f'记录无效 {key}')
        return result

    stamps, brackets = series('stamp'), series('bracket_s')
    dt = np.diff(stamps)
    if (stamps[0] <= 0. or dt.min() <= 0. or dt.max() > .1
            or brackets.min() < 0. or brackets.max() > cfg['max_feedback_gap_s']):
        raise ValueError('预览曝光倒序、间断或反馈夹帧超限')
    tcp, center = series('tcp_pose', 7), series('raw_center_m', 3)
    normal = directions(series('raw_normal', 3))
    n = directions(normal.mean(0))
    point = center-cfg['distance_m']*normal
    orientation = Rotation.from_quat(tcp[:, 3:])
    tcp_angle = np.rad2deg((orientation[0].inv()*orientation).magnitude())
    calibration = info['extrinsic']
    key = dict(mode=info['mode'], frame=info['frame'], target_id=identity,
               handeye_sha256=calibration['sha256'], work_tcp_T_camera=calibration['work_tcp_T_camera'],
               tcp_offset=info['tcp_offset'], distance_m=cfg['distance_m'])
    return key, dict(session=folder.name, samples=count, first_stamp=float(stamps[0]),
                     last_stamp=float(stamps[-1]), gap_max_ms=float(dt.max()*1000.),
                     bracket_max_ms=float(brackets.max()*1000.),
                     reprojection_p95_px=float(np.percentile(series('reprojection_px'), 95)),
                     tcp_start=tcp[0].tolist(), tcp_spread=spread(tcp[:, :3]),
                     tcp_rotation_from_start_deg=float(tcp_angle.max()),
                     center_mean_m=center.mean(0).tolist(), normal_mean=n.tolist(),
                     workpoint_mean_m=point.mean(0).tolist(), center=spread(center),
                     workpoint=spread(point), normal_peak_deg=float(separation(normal, n).max()))


def compare(folders, count=150):
    if count < 2 or len(folders) < 2 or len({p.resolve() for p in folders}) != len(folders):
        raise ValueError('需要至少两个不同会话，每个会话至少两帧')
    configs, views = zip(*(view(folder, count) for folder in folders))
    if any(c != configs[0] for c in configs):
        raise ValueError('不同会话的模式、相机、目标、手眼或 TCP 不一致')
    pairs = []
    for a, b in combinations(views, 2):
        p, q = a['tcp_start'], b['tcp_start']
        turn = Rotation.from_quat(p[3:]).inv()*Rotation.from_quat(q[3:])
        delta = np.subtract(b['workpoint_mean_m'], a['workpoint_mean_m'])*1000.
        pairs.append(dict(sessions=[a['session'], b['session']],
                          tcp_shift_mm=float(np.linalg.norm(np.subtract(p[:3], q[:3]))*1000.),
                          tcp_turn_deg=float(np.rad2deg(turn.magnitude())),
                          center_gap_mm=float(np.linalg.norm(
                              np.subtract(a['center_mean_m'], b['center_mean_m']))*1000.),
                          normal_gap_deg=float(separation(np.array(a['normal_mean']), b['normal_mean'])),
                          workpoint_delta_mm=delta.tolist(), workpoint_gap_mm=float(np.linalg.norm(delta))))
    return dict(scope='仅用于固定目标的组内重复性和组间一致性，需核对静止与视角差异，不能证明绝对精度',
                configuration=configs[0], views=list(views), pairs=pairs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sessions', type=Path, nargs='+')
    parser.add_argument('--frames', type=int, default=150)
    args = parser.parse_args()
    try:
        print(json.dumps(compare(args.sessions, args.frames), ensure_ascii=False, allow_nan=False, indent=2))
    except (KeyError, OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
