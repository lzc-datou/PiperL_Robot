"""Measure observed board-to-TCP error at exposure time in a recorded session."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .trial_report import read_rows


def score(directory):
    info = json.loads((directory/'configuration.json').read_text())
    cfg = info['visual']
    ticks = [r for r in read_rows(directory/'control_ticks.jsonl') if r['active']]
    records = read_rows(directory/'tracking.jsonl')
    observations = [r for r in records if r.get('event') == 'trial_observation' and r['active']]
    valid = [r for r in observations if r.get('raw_normal') is not None and r.get('tcp_pose') is not None]
    # Do not charge an operator stop, a new session or a change of ID
    # to camera transport. Keep real holes within a single lock visible.
    gaps = [b['stamp']-a['stamp'] for a, b in zip(valid, valid[1:])
            if a.get('generation') == b.get('generation') and a.get('target_id') == b.get('target_id')]
    result = dict(reference=('simulated observation at exposure' if info.get('mode') == 'sim'
                            else 'D405 observation at exposure'), tracking_mode=cfg['tracking_mode'],
                  pose_source=cfg.get('pose_source', 'depth'),
                  rejections=dict(Counter(r['cause'] for r in records if r.get('event') == 'marker_rejected')),
                  observation_gaps_over_100ms=sum(g > .1 for g in gaps),
                  expired_ticks=sum(r.get('feedforward_state') == 'expired' for r in ticks),
                  view_limited_ticks=sum(bool(r.get('view_limited')) for r in ticks),
                  distance_m=cfg['distance_m'], observations=len(observations), valid_normals=len(valid),
                  active_ticks=len(ticks), frozen_ticks=sum(bool(r['frozen']) for r in ticks),
                  boundary_ticks=sum(bool(r['boundary']) for r in ticks),
                  joint_limited_ticks=sum(min(r['joint_bound_scale'], r['joint_constraint_scale']) < .999999
                                          for r in ticks),
                  longest_valid_observation_gap_s=float(max(gaps)) if len(gaps) else None)
    reprojection = [r['reprojection_px'] for r in valid if r.get('reprojection_px') is not None]
    if reprojection:
        result['reprojection_px_p50_p95'] = np.percentile(reprojection, [50, 95]).tolist()
    brackets = [1000.*r['bracket_s'] for r in valid if r.get('bracket_s') is not None]
    if brackets:
        result.update(bracket_ms_p50_p95=np.percentile(brackets, [50, 95]).tolist(),
                      exact_brackets=brackets.count(0.))
    commands = [r for r in records if r.get('event') == 'tracked_command']
    for key in ('exposure_to_command_s', 'receive_to_approval_s', 'approval_to_command_s'):
        samples = [1000.*r[key] for r in commands if r.get(key) is not None and np.isfinite(r[key])]
        if samples:
            result[key[:-2]+'_p95_ms'] = float(np.percentile(samples, 95))
            result[key[:-2]+'_max_ms'] = float(max(samples))
    qp = [r['task_priority'] for r in ticks if (r.get('task_priority') or {}).get('solver') == 'joint_qp']
    result.update(configured_solver=info.get('joint_solver', 'unknown'), qp_ticks=len(qp),
                  qp_brakes=sum(p.get('state') == 'brake' for p in qp))
    # Separate prediction expiry from a true zero command far from an approved pose.
    far_zero = []
    for tick in ticks:
        motion = tick.get('motion_diagnostics') or {}
        far_zero.append(bool(tick.get('guard') == 'running' and not tick.get('boundary')
            and not tick.get('frozen') and not tick.get('waiting')
            and motion.get('feedback_weight', motion.get('freshness')) == 0
            and tick.get('jog_rad_s') is not None and not np.any(tick['jog_rad_s'])
            and tick.get('approved_target') and tick.get('feedback_tcp_pose')
            and np.linalg.norm(np.subtract(tick['approved_target'][:3], tick['feedback_tcp_pose'][:3])) > .010))
    result.update(zero_feedback_far_ticks=sum(far_zero),
                  zero_feedback_far_events=sum(flag and (i == 0 or not far_zero[i-1]) for i, flag in enumerate(far_zero)),
                  qp_proactive_ticks=sum(bool(p.get('proactive_limit')) for p in qp),
                  qp_conflict_joints=sorted({j for p in qp for j in p.get('conflict_joints', [])}))
    if qp:
        result['qp_solve_p99_ms'] = float(np.percentile([p['solve_ms'] for p in qp], 99))
    paired = [r for r in valid if r.get('filtered_normal') is not None]
    if paired:
        delta = np.array([np.subtract(r['filtered_normal'], r['raw_normal']) for r in paired])
        result['normal_filter_offset_p95_mm'] = float(1000.*cfg['distance_m']*np.percentile(
            np.linalg.norm(delta, axis=1), 95))
    if valid:
        pose = np.array([r['tcp_pose'] for r in valid])
        normal = np.array([r['raw_normal'] for r in valid])
        normal /= np.linalg.norm(normal, axis=1)[:, None]
        target = np.array([r['raw_center_m'] for r in valid])-cfg['distance_m']*normal
        mm = 1000*np.linalg.norm(pose[:, :3]-target, axis=1)
        axis = Rotation.from_quat(pose[:, 3:]).apply([0, 0, 1])
        angles = np.rad2deg(np.arccos(np.clip((axis*normal).sum(axis=1), -1, 1)))
        result.update(position_rms_mm=float(np.sqrt(np.mean(mm**2))),
                      position_p95_mm=float(np.percentile(mm, 95)), position_max_mm=float(mm.max()),
                      within_1mm_fraction=float(np.mean(mm < 1.)),
                      within_10mm_fraction=float(np.mean(mm <= 10)), normal_p95_deg=float(np.percentile(angles, 95)),
                      normal_max_deg=float(angles.max()))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    print(json.dumps(score(parser.parse_args().session), indent=2, ensure_ascii=False))
