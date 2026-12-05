"""Pure geometry and source-time checks used before accepting hand-eye samples."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def checked_transform(value):
    transform = np.asarray(value, dtype=float)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError('位姿必须是有限的 4×4 矩阵。')
    rotation = transform[:3, :3]
    if (not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6)):
        raise ValueError('位姿旋转必须是有效的右手正交矩阵。')
    return transform


def check_observability(robot_matrices, min_span_deg=15.0, min_axis_ratio=0.1):
    """Reject insufficient rotational excitation; this is not an accuracy score."""
    if not 0 < min_span_deg < 180 or not 0 < min_axis_ratio <= 1:
        raise ValueError('旋转跨度阈值应在 (0,180) 度，轴比例阈值应在 (0,1]。')
    if len(robot_matrices) < 3:
        raise ValueError('至少需要三个姿态，且包含绕两个非平行轴的充分旋转。')
    rotations = [Rotation.from_matrix(checked_transform(t)[:3, :3]) for t in robot_matrices]
    vectors = np.array([(a.inv() * b).as_rotvec() for i, a in enumerate(rotations)
                        for b in rotations[i + 1:]])
    span = float(np.degrees(np.max(np.linalg.norm(vectors, axis=1))))
    singular = np.linalg.svd(vectors, compute_uv=False)
    ratio = float(singular[1] / singular[0]) if singular[0] > 1e-12 else 0.0
    if span < min_span_deg or ratio < min_axis_ratio:
        raise ValueError(
            f'姿态旋转不足或退化：最大相对旋转 {span:.2f}°（要求 ≥{min_span_deg:g}°），'
            f'第二/第一轴比例 {ratio:.3f}（要求 ≥{min_axis_ratio:g}）。'
            '请增加绕两个非平行轴的旋转；重复姿态、纯平移和单轴旋转不能完成标定。')
    return {'samples': len(rotations), 'pairwise_rotation_max_deg': span,
            'rotation_axis_singular_values': singular.tolist(), 'second_axis_ratio': ratio,
            'min_span_deg': min_span_deg, 'min_axis_ratio': min_axis_ratio,
            'note': 'Rotational excitation heuristic only; not calibration accuracy.'}


def _history(history):
    if not history:
        raise ValueError('尚未收到机器人反馈。')
    times = np.asarray([entry[0] for entry in history], dtype=float)
    transforms = np.asarray([entry[1] for entry in history], dtype=float)
    if not np.isfinite(times).all():
        raise ValueError('反馈源时间戳不是有限值。')
    if transforms.shape != (len(history), 4, 4) or not np.isfinite(transforms).all():
        raise ValueError('位姿必须是有限的 4×4 矩阵。')
    rotations = transforms[:, :3, :3]
    if (not np.allclose(transforms[:, 3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(np.swapaxes(rotations, 1, 2) @ rotations, np.eye(3), atol=1e-6)
            or not np.allclose(np.linalg.det(rotations), 1.0, atol=1e-6)):
        raise ValueError('位姿旋转必须是有效的右手正交矩阵。')
    unique = {}
    for timestamp, transform in zip(times.tolist(), transforms):
        if timestamp in unique and not np.allclose(unique[timestamp], transform, atol=1e-9):
            raise ValueError('同一反馈源时间戳包含不同位姿。')
        unique[timestamp] = transform
    return sorted(unique.items())


def interpolate_transform(history, target_time, max_gap_s=0.05):
    """Interpolate translation/rotation between source stamps, never extrapolate."""
    if not np.isfinite(target_time) or not 0 < max_gap_s <= 1:
        raise ValueError('插值时间或反馈间隔配置无效。')
    samples = _history(history)
    times = np.array([entry[0] for entry in samples])
    index = int(np.searchsorted(times, target_time))
    if index < len(times) and times[index] == target_time:
        timestamp, value = samples[index]
        return value.copy(), {'before_stamp_s': timestamp, 'after_stamp_s': timestamp,
                              'bracket_gap_s': 0.0, 'interpolation_fraction': 0.0}
    if index == 0 or index == len(times):
        raise ValueError('图像曝光时间尚未被机器人反馈包围，禁止外推。')
    before_time, before = samples[index - 1]
    after_time, after = samples[index]
    gap = after_time - before_time
    if gap > max_gap_s + 1e-9:
        raise ValueError(f'曝光时刻附近反馈间隔 {gap:.4f} s 超过 {max_gap_s:g} s。')
    fraction = (target_time - before_time) / gap
    value = np.eye(4)
    value[:3, 3] = before[:3, 3] * (1 - fraction) + after[:3, 3] * fraction
    value[:3, :3] = Slerp([before_time, after_time], Rotation.from_matrix(
        np.stack([before[:3, :3], after[:3, :3]])))(target_time).as_matrix()
    return value, {'before_stamp_s': before_time, 'after_stamp_s': after_time,
                   'bracket_gap_s': gap, 'interpolation_fraction': fraction}


def stationary_window(history, end_time, duration_s=1.0, max_translation_m=0.001,
                      max_rotation_deg=0.2, max_gap_s=0.1):
    """Require full source-time coverage and small change from the window start."""
    limits = [duration_s, max_translation_m, max_rotation_deg, max_gap_s]
    if not np.isfinite([end_time, *limits]).all() or not all(v > 0 for v in limits):
        raise ValueError('停稳检查参数必须为有限正数。')
    samples = _history(history)
    start_time = end_time - duration_s
    if samples[0][0] > start_time or samples[-1][0] < end_time:
        raise ValueError(f'尚未覆盖完整 {duration_s:g} 秒停稳窗口。')
    start, _ = interpolate_transform(samples, start_time, max_gap_s)
    end, _ = interpolate_transform(samples, end_time, max_gap_s)
    window = [(start_time, start), *[(t, value) for t, value in samples
                                  if start_time < t < end_time], (end_time, end)]
    max_gap = float(np.max(np.diff([t for t, _ in window])))
    if max_gap > max_gap_s + 1e-9:
        raise ValueError(f'停稳窗口反馈缺失，最大间隔 {max_gap:.4f} s。')
    values = np.array([value for _, value in window])
    translation = float(np.max(np.linalg.norm(values[:, :3, 3] - start[:3, 3], axis=1)))
    rotation = float(np.degrees(np.max((Rotation.from_matrix(start[:3, :3]).inv()
                                      * Rotation.from_matrix(values[:, :3, :3])).magnitude())))
    if translation > max_translation_m or rotation > max_rotation_deg:
        raise ValueError(f'机械臂尚未停稳：窗口内平移变化 {translation * 1000:.3f} mm，'
                         f'旋转变化 {rotation:.3f}°；要求 ≤{max_translation_m * 1000:g} mm、'
                         f'≤{max_rotation_deg:g}°。')
    return {'start_stamp_s': start_time, 'end_stamp_s': end_time,
            'duration_s': duration_s, 'unique_source_samples': len(window),
            'max_source_gap_s': max_gap, 'translation_from_start_mm': translation * 1000,
            'rotation_from_start_deg': rotation, 'max_translation_m': max_translation_m,
            'max_rotation_deg': max_rotation_deg}


def _board_residuals(robot_matrices, marker_matrices, transform):
    boards = np.array([a @ transform @ b for a, b in zip(robot_matrices, marker_matrices)])
    t_mean = np.mean(boards[:, :3, 3], axis=0)
    t_err_mm = np.linalg.norm(boards[:, :3, 3] - t_mean, axis=1) * 1000.0
    rotations = Rotation.from_matrix(boards[:, :3, :3])
    r_mean = rotations.mean()
    r_err_deg = np.degrees((r_mean.inv() * rotations).magnitude())
    return t_err_mm, r_err_deg, t_mean, r_mean


def _nonlinear_refine(robot_matrices, marker_matrices, x_init):
    from scipy.optimize import least_squares

    _, _, t_y0, r_y0 = _board_residuals(robot_matrices, marker_matrices, x_init)
    x0 = np.concatenate([
        Rotation.from_matrix(x_init[:3, :3]).as_rotvec(),
        x_init[:3, 3],
        r_y0.as_rotvec(),
        t_y0,
    ])

    def residuals(params):
        rx = Rotation.from_rotvec(params[0:3]).as_matrix()
        tx = params[3:6]
        ry_t = Rotation.from_rotvec(params[6:9]).as_matrix().T
        ty = params[9:12]
        x = np.eye(4)
        x[:3, :3], x[:3, 3] = rx, tx
        out = []
        for a, b in zip(robot_matrices, marker_matrices):
            y = a @ x @ b
            out.extend((y[:3, 3] - ty) * 1000.0)
            out.extend(np.degrees(Rotation.from_matrix(ry_t @ y[:3, :3]).as_rotvec()) * 5.0)
        return np.asarray(out, dtype=float)

    solution = least_squares(residuals, x0, method='lm', max_nfev=300)
    refined = np.eye(4)
    refined[:3, :3] = Rotation.from_rotvec(solution.x[0:3]).as_matrix()
    refined[:3, 3] = solution.x[3:6]
    return checked_transform(refined)


def solve_handeye_robust(robot_matrices, marker_matrices, method='horaud', *,
                         outlier_reject=True, nonlinear_refine=True,
                         outlier_max_mm=10.0, min_inliers=6,
                         min_span_deg=15.0, min_axis_ratio=0.1):
    """Solve AX=XB with optional iterative outlier rejection and SE(3) nonlinear refinement."""
    import cv2

    method_map = {
        'tsai': cv2.CALIB_HAND_EYE_TSAI,
        'park': cv2.CALIB_HAND_EYE_PARK,
        'horaud': cv2.CALIB_HAND_EYE_HORAUD,
        'andreff': cv2.CALIB_HAND_EYE_ANDREFF,
        'daniilidis': cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    key = method.strip().lower()
    if key not in method_map:
        raise ValueError(f'handeye_method={method!r} 无效，可选值为 {", ".join(method_map)}。')
    robots = [checked_transform(t) for t in robot_matrices]
    markers = [checked_transform(t) for t in marker_matrices]
    if len(robots) != len(markers) or len(robots) < 3:
        raise ValueError('机械臂与标定板位姿数量不匹配或不足 3 组。')

    def solve_linear(indices):
        rot, trans = cv2.calibrateHandEye(
            [robots[i][:3, :3] for i in indices],
            [robots[i][:3, 3] for i in indices],
            [markers[i][:3, :3] for i in indices],
            [markers[i][:3, 3] for i in indices],
            method=method_map[key],
        )
        if not np.isfinite(rot).all() or not np.isfinite(trans).all():
            raise RuntimeError(f'{key} 求解失败，请补充绕不同轴旋转的姿态。')
        mat = np.eye(4)
        mat[:3, :3], mat[:3, 3] = rot, np.asarray(trans, dtype=float).reshape(3)
        return checked_transform(mat)

    inliers = list(range(len(robots)))
    rejected = []
    transform = solve_linear(inliers)

    if outlier_reject:
        max_drops = max(0, min(len(robots) - min_inliers, len(robots) // 4))
        for _ in range(max_drops):
            t_err, _, _, _ = _board_residuals(
                [robots[i] for i in inliers], [markers[i] for i in inliers], transform)
            worst_pos = int(np.argmax(t_err))
            worst_err = float(t_err[worst_pos])
            median = float(np.median(t_err))
            mad = float(np.median(np.abs(t_err - median))) * 1.4826
            threshold = max(float(outlier_max_mm), median + max(3.0 * mad, 4.0))
            if worst_err <= threshold:
                break
            candidate = [idx for pos, idx in enumerate(inliers) if pos != worst_pos]
            try:
                check_observability([robots[i] for i in candidate],
                                    min_span_deg=min_span_deg, min_axis_ratio=min_axis_ratio)
                cand_transform = solve_linear(candidate)
            except (ValueError, RuntimeError):
                break
            rejected.append(inliers[worst_pos])
            inliers = candidate
            transform = cand_transform

    inlier_robots = [robots[i] for i in inliers]
    inlier_markers = [markers[i] for i in inliers]
    t_lin, r_lin, _, _ = _board_residuals(inlier_robots, inlier_markers, transform)
    lin_rms = float(np.sqrt(np.mean(t_lin ** 2)))
    refined_used = False
    if nonlinear_refine:
        try:
            cand = _nonlinear_refine(inlier_robots, inlier_markers, transform)
            t_ref, r_ref, _, _ = _board_residuals(inlier_robots, inlier_markers, cand)
            ref_rms = float(np.sqrt(np.mean(t_ref ** 2)))
            if ref_rms <= lin_rms + 1e-6:
                transform = cand
                refined_used = True
        except (ValueError, RuntimeError):
            pass

    t_in, r_in, t_mean, r_mean = _board_residuals(inlier_robots, inlier_markers, transform)
    all_boards = np.array([a @ transform @ b for a, b in zip(robots, markers)])
    all_t_err = np.linalg.norm(all_boards[:, :3, 3] - t_mean, axis=1) * 1000.0
    all_r_err = np.degrees((r_mean.inv() * Rotation.from_matrix(all_boards[:, :3, :3])).magnitude())
    inlier_set = set(inliers)
    per_sample = [
        {
            'index': i,
            'used': i in inlier_set,
            'target_dist_mm': float(np.linalg.norm(markers[i][:3, 3]) * 1000.0),
            'translation_err_mm': float(all_t_err[i]),
            'rotation_err_deg': float(all_r_err[i]),
        }
        for i in range(len(robots))
    ]
    diagnostics = {
        'handeye_method': key,
        'nonlinear_refined': refined_used,
        'samples': len(inliers),
        'samples_total': len(robots),
        'rejected_indices': rejected,
        'translation_spread_max_mm': float(np.max(t_in)),
        'translation_spread_rms_mm': float(np.sqrt(np.mean(t_in ** 2))),
        'rotation_spread_mean_deg': float(np.mean(r_in)),
        'rotation_spread_max_deg': float(np.max(r_in)),
        'per_sample': per_sample,
    }
    return transform, diagnostics
