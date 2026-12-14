"""Generate a read-only identification report and machine-readable diagnostics."""

import hashlib
from pathlib import Path

import numpy as np

from .identify import estimate
from .model import SDK, URDF, current_scales, gravity


def report(rows, sources, down, reference=None, reference_file=None):
    result = dict(
        frame='link6',
        gravity_base_m_s2=gravity(down).tolist(),
        scales_nm_per_a=current_scales().tolist(),
        inputs_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (URDF, SDK)},
        sources=sources,
        reference_file=reference_file,
        mit=estimate(rows, 6, down, reference),
        movej=estimate(rows, 1, down, reference),
    )
    return result


def _display(p):
    if not p:
        return '— | —'
    c = p['com_link6_m']
    xyz = '无物理解' if c is None else '，'.join(f'{v*1000:+.1f}' for v in c)
    return f"{p['mass_kg']*1000:.1f} | {xyz}"


def markdown(data):
    lines = [
        '# PiPER-L 末端静态负载辨识',
        '',
        '只读离线估计。所有数值均未下发，未生成控制器配置。只有通过数据检查的模式才有 result。',
        '',
        f"基座重力向量为 {np.round(data['gravity_base_m_s2'], 5).tolist()} m/s²。"
        '质心相对于驱动的 link6 法兰原点，使用法兰轴方向。',
        '',
        '采用空载配对差分。' if data['reference_file'] else '采用 URDF 裸臂模型，无实测空载对照。',
        '',
        '| 反馈模式 | 静止段 | 边界剔除 | 未配对 | 合并重复 | 独立姿态 | 结论 |',
        '| --- | ---: | ---: | ---: | ---: | ---: | --- |',
    ]
    modes = [('MIT', data['mit']), ('MoveJ', data['movej'])]
    for name, fit in modes:
        status = '通过离线检查' if fit['result'] else '不通过'
        lines.append(
            f"| {name} | {fit['samples']} | {fit['near_limit']} | {fit['unmatched']} | "
            f"{fit['repeated']} | {fit['poses']} | **{status}** |"
        )
    for name, fit in modes:
        lines += ['', '## ' + name, '']
        if fit['reasons']:
            lines += ['**没有可用参数。** 下列数值仅供诊断。', '']
            lines.extend('- ' + why for why in fit['reasons'])
            lines.append('')
        if 'joint_range_deg' in fit:
            ranges = fit['joint_range_deg']
            lines += [
                '参与拟合的实际角度范围为 '
                + '，'.join(f'J{i+1} [{lo:.3f}°, {hi:.3f}°]' for i, (lo, hi) in enumerate(ranges))
                + '。',
                '',
            ]
        if not fit['candidate']:
            continue
        lines += [
            f"观测矩阵秩为 {fit['rank']}/4，按 0.10 m 尺度归一化后的条件数为 {fit['condition']:.2f}。",
            '',
            '| 电流残差拟合方法 | 质量 g | 质心 X，Y，Z 毫米 |',
            '| --- | ---: | --- |',
        ]
        for key, title in [
            ('candidate', 'Huber 稳健拟合'),
            ('least_squares', '最小二乘'),
            ('with_joint_offsets', 'Huber 加每轴常值偏置'),
        ]:
            if key in fit:
                lines.append(f'| {title} | {_display(fit[key])} |')
        if 'cv_rmse_nm' not in fit:
            continue
        low, high = fit['cv_mass_range_kg']
        lines += [
            '',
            f'依次留出一组完整姿态后，训练得到的质量范围为 {1000*low:.1f} 至 {1000*high:.1f} g。'
            '该范围只反映删去单组的敏感性，不是质量置信区间。',
            '',
            '| 轴 | 未补偿 RMS N·m | 留出 RMS N·m | 留出 RMS A | 近似重复姿态最大残差跨度 N·m |',
            '| --- | ---: | ---: | ---: | ---: |',
        ]
        for j, (before, after, span) in enumerate(
            zip(fit['bare_rmse_nm'], fit['cv_rmse_nm'], fit['repeat_span_nm'])
        ):
            lines.append(
                f'| J{j+1} | {before:.3f} | {after:.3f} | {after/current_scales()[j]:.3f} | {span:.3f} |'
            )
        lines += ['', '以逐姿态留出的预测误差检查泛化。整体误差降低仍需同时满足单轴误差和重复性检查。']
    lines += [
        '',
        '## 数据追溯',
        '',
        '各模式独立统计。先剔除距 URDF 任一限位不超过 2° 的记录，再按 3° 邻近关系合并。'
        '水平正装时，J1 转动不改变静态重力，合并时忽略 J1。',
        '',
        '检查阈值是本工具的工程筛查标准。静摩擦、线束牵拉、接触和模型偏差均可能影响电流。'
        '对重复性差或估计不稳定的记录，优先核对空载与装载时同模式、相近姿态、相同接近方向的数据。',
        '',
        '| 来源 | 完整测量组 | 静止段 |',
        '| --- | ---: | ---: |',
    ]
    for src in data['sources']:
        lines.append(f"| `{src['source']}` | {src.get('valid', '—')} | {src['holds']} |")
    if data['reference_file']:
        lines += ['', f"空载数据来自 `{Path(data['reference_file'])}`。"]
    lines += [
        '',
        '逐段记录见 [poses.json](poses.json)，完整诊断、换算系数及模型文件摘要见 [report.json](report.json)。',
    ]
    return '\n'.join(lines) + '\n'
