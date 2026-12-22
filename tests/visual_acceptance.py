"""Common fail-closed checks for the two simulated D405 image trials."""
import json

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.visual_servo.geometry import uses_joint_qp


def speed_floor(grid, target, maximum):
    """Necessary lower bound on peak Euclidean error for a speed-limited TCP.

    For any pair of times D <= 2 * peak_error + maximum * dt. Sample
    multiple lags for a cheap certificate, not a trajectory optimizer.
    """
    best = 0.
    for lag in range(1, min(len(grid), 101)):
        distance = np.linalg.norm(target[lag:]-target[:-lag], axis=1)
        best = max(best, np.max(distance-maximum*(grid[lag:]-grid[:-lag])))
    return float(500.*best)


def peak_roll(base, quaternions):
    # Independent swing-twist calculation from feedback, including when the
    # joint solver is not called. Do not reset the anchor during the trial.
    relative = (Rotation.from_matrix(base[:3, :3]).inv()*Rotation.from_quat(quaternions)).as_quat()
    if not len(relative) or np.min(np.hypot(relative[:, 2], relative[:, 3])) < 1e-7:
        return 180.
    return float(np.rad2deg(2.*np.arctan2(abs(relative[:, 2]), abs(relative[:, 3]))).max())


def evaluate(directory, result, rows, roll):
    info = json.loads((directory/'configuration.json').read_text())
    unified = uses_joint_qp(info['visual'])
    invalid = sum(bool(
        r['servo_code'] != 0 or r.get('stop_servo_code') or r['target_id'] != 100
        or not r['guard_visual_mode'] or not r['active'] or r['guard'] != 'running'
        or r['waiting'] or r['frozen'] or r['boundary'] or r.get('joint_brake_reason')
    ) for r in rows)
    missing = sum(bool(np.any(r['jog_rad_s']) and (not r.get('task_priority')
                  or unified and r['task_priority'].get('solver') != 'joint_qp')) for r in rows)
    dynamics = [(r.get('motion_diagnostics') or {}).get('overload', 0.) for r in rows]
    result['overload_ticks'] = sum(value > 0. for value in dynamics)
    result['servo_protection_ticks'] = sum(bool(r.get('servo_code') or r.get('stop_servo_code')) for r in rows)
    result['frozen_ticks'] = sum(bool(r['frozen']) for r in rows)
    solves = sum(bool(r.get('task_priority')) for r in rows)
    result.update(invalid_ticks=invalid, missing_solver_ticks=missing, solved_ticks=solves,
                  feedback_roll_deg=roll, peak_roll_deg=max(roll, result.get('peak_roll_deg', 0.)))
    result['position_1mm_pass'] = bool(result.get('reference_feasible_1mm') is not False
                                      and result['coverage'] and not invalid
                                      and not result['joint_limited_ticks'] and result['position_max_mm'] < 1.)
    result['normal_pass'] = bool(result['coverage'] and not invalid and result['angle_max_deg'] <= 2.)
    result['predictive_pass'] = bool(
        solves and not missing and result['position_1mm_pass'] and result['normal_pass']
        and result.get('turn_overshoot_mm', np.inf) < 1. and not result['solver_brakes']
        and result['solver_p99_ms'] < 2. and np.isfinite(result['peak_roll_deg']))


def meets_three_mm(row):
    """Independent acceptance for noisy trials. Preserve the original 1 mm gate."""
    return _meets_limit(row, 3.)


def meets_one_mm(row):
    """Check every applicable position metric and the same non-position gates."""
    return row.get('reference_feasible_1mm') is not False and _meets_limit(row, 1.)


def _meets_limit(row, limit):
    if row.get('error') or not row.get('coverage') or not row.get('normal_pass'):
        return False
    required_zero = ('invalid_ticks', 'missing_solver_ticks', 'servo_protection_ticks',
                     'solver_brakes', 'joint_limited_ticks', 'interrupted_ticks')
    if (type(row.get('solved_ticks')) is not int or row['solved_ticks'] <= 0
            or any(row.get(key) != 0 for key in required_zero)):
        return False
    metrics = ['position_max_mm', 'position_p95_mm', 'position_rms_mm']
    if 'feedback_position_max_mm' in row:
        metrics.append('feedback_position_max_mm')
    if any(key.startswith('probe_') for key in row):
        angle = row.get('probe_angle_max_deg')
        if row.get('probe_coverage') is not True or type(angle) not in (int, float) or not 0 <= angle <= 2.:
            return False
        metrics.extend(['probe_position_max_mm', 'probe_position_p95_mm', 'probe_position_rms_mm'])
    if row.get('scenario') == 'still':
        metrics.append('steady_tcp_scatter_mm')
    elif row.get('scenario') in ('combined', 'sweep', 'circle', 'reversal', 'micro', 'tilt', 'translate',
                                 'smooth_translate', 'smooth_combined', 'smooth_reversal'):
        metrics.append('turn_overshoot_mm')
    elif 'turn_overshoot_mm' in row:
        metrics.append('turn_overshoot_mm')
    if any(type(row.get(k)) not in (int, float) or not 0 <= row[k] < np.inf
           for k in [*metrics, 'solver_p99_ms', 'peak_roll_deg']):
        return False
    peak = max(row[k] for k in metrics)
    return ((peak < limit if limit == 1. else peak <= limit)
            and row['solver_p99_ms'] < 2.)
