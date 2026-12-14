"""Static identification, with pose-blocked validation. No controller configuration."""

import math

import numpy as np
from scipy.cluster.hierarchy import fclusterdata
from scipy.optimize import linear_sum_assignment

from .model import DOWN, current_scales, gravity, joint_limits, regressor, vector
from .stationary import MERGE_RAD

MARGIN = math.radians(2)
PAIR_TOL = math.radians(0.5)
MIN_POSES = 12
HUBER_A = 0.08
MAX_CONDITION = 50.0
MAX_MASS_CHANGE = 0.20
MAX_CENTER_CHANGE_M = 0.030
# Scaling puts mass and the first moment of a tool 10 cm long on similar scales.
PARAM_SCALE = np.array([1.0, 0.1, 0.1, 0.1])


def eligible(row):
    q = vector(row['q'], 6)
    vector(row['current'], 6)
    lo, hi = joint_limits()
    return bool(np.all((q > lo + MARGIN) & (q < hi - MARGIN)))


def groups(rows, down=DOWN):
    """Single linkage keeps any near-repeats in the same validation fold."""
    if not rows:
        return []
    q = np.array([vector(r['q'], 6) for r in rows])
    if np.linalg.norm(gravity(down)[:2]) < 1e-9:
        q = q[:, 1:]  # Base yaw cannot change the gravity excitation.
    if len(rows) == 1:
        return [[0]]
    labels = fclusterdata(q, MERGE_RAD, criterion='distance', metric='chebyshev', method='single')
    return [np.flatnonzero(labels == label).tolist() for label in dict.fromkeys(labels)]


def _match(rows, reference):
    """One-to-one matching, all six joints. Prefer cardinality over distance."""
    if not rows or not reference:
        return []
    q = np.array([r['q'] for r in rows])
    base = np.array([r['q'] for r in reference])
    distance = np.abs(q[:, None, :] - base).max(axis=2)
    invalid = distance > PAIR_TOL
    # A session cannot be used as its own reference, even after re-export.
    for i, loaded in enumerate(rows):
        for j, empty in enumerate(reference):
            if (
                loaded.get('start_s') is not None
                and loaded['start_s'] == empty.get('start_s')
                and loaded.get('source') == empty.get('source')
            ):
                invalid[i, j] = True
    a, b = linear_sum_assignment(np.where(invalid, (len(rows) + 1) * PAIR_TOL, distance))
    return [(rows[i], reference[j]) for i, j in zip(a, b) if not invalid[i, j]]


def pair_rows(usable, mode, reference):
    if reference is None:
        return [(r, None) for r in usable]
    return _match(usable, [r for r in reference if r['mode'] == mode and eligible(r)])


def _solve(Y, measured, bias=False, robust=True):
    """Huber IRLS in amperes. Estimate nuisance joint intercepts only for diagnostics."""
    scales = current_scales()
    A = (Y * PARAM_SCALE / scales[None, :, None]).reshape(-1, 4)
    b = (measured / scales).ravel()
    if bias:
        A = np.column_stack((A, np.tile(np.eye(6), (len(Y), 1))))
    beta, _, rank, singular = np.linalg.lstsq(A, b, rcond=None)
    if rank < A.shape[1]:
        return None, int(rank), None
    if robust:
        for _ in range(50):
            w = np.sqrt(HUBER_A / np.maximum(np.abs(A @ beta - b), HUBER_A))
            updated = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)[0]
            if np.max(np.abs(updated - beta)) < 1e-9:
                beta = updated
                break
            beta = updated
    return beta[:4] * PARAM_SCALE, int(rank), float(singular[0] / singular[-1])


def _parameters(beta):
    if beta is None:
        return None
    return dict(
        mass_kg=float(beta[0]),
        first_moment_kg_m=beta[1:].tolist(),
        com_link6_m=(beta[1:] / beta[0]).tolist() if beta[0] > 1e-6 else None,
    )


def _disagrees(beta, other):
    if other is None or min(beta[0], other[0]) <= 1e-6:
        return True
    return (
        abs(other[0] / beta[0] - 1) > MAX_MASS_CHANGE
        or np.linalg.norm(other[1:] / other[0] - beta[1:] / beta[0]) > MAX_CENTER_CHANGE_M
    )


def _rms(e):
    return np.sqrt(np.mean(e**2, axis=0))


def estimate(rows, mode=6, down=DOWN, reference=None):
    """Identify one mode at a time. A rejected run never has a usable 'result'."""
    if mode not in (1, 6):
        raise ValueError('只支持 MIT 或 MoveJ 静止记录')
    gravity(down)
    selected = [r for r in rows if r['mode'] == mode]
    usable = [r for r in selected if eligible(r)]
    pairs = pair_rows(usable, mode, reference)
    blocks = groups([r for r, _ in pairs], down)
    failures = []
    info = dict(
        mode=mode,
        samples=len(selected),
        near_limit=len(selected) - len(usable),
        paired=reference is not None,
        unmatched=len(usable) - len(pairs),
        poses=len(blocks),
        repeated=len(pairs) - len(blocks),
        reasons=failures,
        result=None,
        candidate=None,
    )
    if len(blocks) < MIN_POSES:
        failures.append(f'独立姿态少于 {MIN_POSES} 组')
    if not blocks:
        return info

    angles = np.rad2deg([row['q'] for row, _ in pairs])
    info['joint_range_deg'] = np.stack((angles.min(0), angles.max(0)), axis=1).tolist()

    # Subtract the predicted bare-arm torque at each measured position. For
    # paired sessions this also corrects the small mismatch in joint positions.
    design, target, spans = [], [], []
    scales = current_scales()
    for block in blocks:
        ys, ts = [], []
        for i in block:
            row, empty = pairs[i]
            bare, y = regressor(row['q'], down)
            t = scales * row['current'] - bare
            if empty is not None:
                t -= scales * empty['current'] - regressor(empty['q'], down)[0]
            ys.append(y)
            ts.append(t)
        design.append(np.mean(ys, axis=0))
        target.append(np.median(ts, axis=0))
        spans.append(np.ptp(ts, axis=0))
    Y, measured = np.array(design), np.array(target)
    beta, rank, condition = _solve(Y, measured)
    info.update(rank=rank, condition=condition, repeat_span_nm=np.max(spans, axis=0).tolist())
    if beta is None:
        failures.append('观测矩阵不满秩，无法分离质量与三轴一阶矩')
        return info
    info['candidate'] = _parameters(beta)
    if condition > MAX_CONDITION:
        failures.append('姿态激励不足，缩放后的条件数超过 50')
    if beta[0] <= 1e-6 or np.linalg.norm(beta[1:]) > 0.25 * beta[0]:
        failures.append('质量非正或质心超出本工具 250 mm 的检查范围')
    if len(blocks) < MIN_POSES:
        return info

    bias_fit = _solve(Y, measured, bias=True)[0]
    info['with_joint_offsets'] = _parameters(bias_fit)
    info['least_squares'] = _parameters(_solve(Y, measured, robust=False)[0])
    if _disagrees(beta, bias_fit):
        failures.append('允许每轴常值偏置后结果不可辨识，或质量变化超过 20% / 质心变化超过 30 mm')
    # Evaluate on completely held-out pose clusters, with no fitted offsets.
    errors, fits = [], []
    for i in range(len(blocks)):
        train = np.arange(len(blocks)) != i
        fit, _, cond = _solve(Y[train], measured[train])
        if fit is None or cond > MAX_CONDITION:
            failures.append('去掉一个姿态后观测矩阵退化')
            return info
        errors.append(measured[i] - Y[i] @ fit)
        fits.append(fit)
    errors = np.array(errors)
    masses = np.array(fits)[:, 0]
    active = np.max(np.abs(Y), axis=(0, 2)) > 1e-7
    before = float(np.linalg.norm((measured / scales)[:, active]))
    after = float(np.linalg.norm((errors / scales)[:, active]))
    info.update(
        cv_rmse_nm=_rms(errors).tolist(),
        bare_rmse_nm=_rms(measured).tolist(),
        cv_mass_range_kg=[float(masses.min()), float(masses.max())],
        cv_current_ratio=after / before if before > 1e-9 else None,
    )
    if any(_disagrees(beta, x) for x in fits):
        failures.append('对单个姿态敏感，留一后质量变化超过 20% 或质心变化超过 30 mm')
    if before <= 1e-9 or after > 0.80 * before:
        failures.append('留出姿态的有效轴电流总误差改善不足 20%')
    if np.any((_rms(errors) / scales)[active] > HUBER_A):
        failures.append('留出姿态中有有效轴的电流均方根误差超过 0.08 A')
    if np.any((np.max(spans, axis=0) / scales)[active] > 2 * HUBER_A):
        failures.append('近似重复姿态的残差电流跨度超过 0.16 A')
    if not failures:
        info['result'] = info['candidate']
    return info
