"""Read-only diagnostics. All transforms are in metres, joint angles in radians."""
import numpy as np
from scipy.spatial.transform import Rotation

# PiPER-L Modified DH reference supplied with the calibration request.
# d (mm), a (mm), alpha (deg), theta offset (deg)
MDH = [(123, 0, 0, 0), (0, 0, -90, -172.22), (0, 338.23, 0, -102.78),
       (320.75, -23.01, 90, 0), (0, 0, -90, 0), (91, 0, 90, 0)]


def flange(q):
    result = np.eye(4)
    for angle, (d, a, alpha, offset) in zip(q, MDH, strict=True):
        link = np.eye(4)
        rx = Rotation.from_euler('x', alpha, degrees=True).as_matrix()
        link[:3, :3] = rx @ Rotation.from_euler('z', angle + np.radians(offset)).as_matrix()
        link[:3, 3] = rx @ [a/1000, 0, d/1000]
        result = result @ link
    return result


def nearest_joint(cache, exposure_ns, topic):
    if not cache:
        return None
    key = min(cache, key=lambda t: abs(t - exposure_ns))
    msg = cache[key]
    if abs(key - exposure_ns) > 20_000_000 or len(msg.name) != len(msg.position):
        return None
    names = [f'joint{i}' for i in range(1, 7)]
    if any(msg.name.count(name) != 1 for name in names):
        return None
    q = [float(msg.position[msg.name.index(name)]) for name in names]
    if not np.isfinite(q).all():
        return None
    return dict(topic=topic, stamp_ns=key, delta_ms=(key-exposure_ns)/1e6, radians=q)


def correlations(x, errors):
    return [float(np.corrcoef(x, y)[0, 1])
            if len(x) >= 5 and np.std(x) > 1e-8 and np.std(y) > 1e-8 else None
            for y in errors.T]


def diagnose(samples, poses, spread):
    xyz = poses[:, :3, 3] * 1000
    errors = xyz - xyz.mean(axis=0)
    reach = np.linalg.norm(np.array([s['base_T_end'] for s in samples])[:, :2, 3], axis=1)*1000
    rows = []
    offsets, joints, indices, groups = [], [], [], {}
    for i, sample in enumerate(samples):
        joint = sample.get('joint_feedback')
        group = sample.get('repeat_group')
        if group:
            groups.setdefault(group, []).append(i)
        if joint:
            q = joint['radians']
            indices.append(i)
            joints.append(np.degrees(q))
            offsets.append(np.linalg.inv(flange(q)) @ sample['base_T_end'])
        rows.append(dict(sample=i+1, reach_mm=float(reach[i]), residual_mm=errors[i].tolist(),
                         group=group, reprojection_px=sample.get('reprojection_rms_px'),
                         joints_deg=joints[-1].tolist() if joint else None,
                         joint_delta_ms=joint['delta_ms'] if joint else None))
    corr = {'reach_mm': correlations(reach, errors)}
    if joints:
        for j, angles in enumerate(np.array(joints).T):
            corr[f'J{j+1}'] = correlations(angles, errors[indices])
    return dict(std_mm=xyz.std(axis=0).tolist(), rows=rows, correlations_xyz=corr,
                p95_mm=float(np.percentile(np.linalg.norm(errors, axis=1), 95)),
                joint_count=len(joints), implied_flange_T_tcp=spread(np.array(offsets)) if len(offsets)>=2 else None,
                repeats={k: spread(poses[v]) for k, v in groups.items() if len(v)>=2})


def diagnostic_lines(data):
    def fmt(values):
        return ' / '.join('—' if v is None else f'{v:.3f}' for v in values)
    lines = ['', '## 固定板诊断', '',
             f'XYZ 标准差（mm） {fmt(data["std_mm"])}。到组均值的距离 P95 为 {data["p95_mm"]:.3f} mm，仅描述这批样本。',
             f'有效关节反馈 {data["joint_count"]}/{len(data["rows"])}。缺失项用 — 表示。',
             '', '|编号|重复组|伸展 mm|ΔX / ΔY / ΔZ mm|重投影 RMS px|关节时间差 ms|J1 至 J6 °|',
             '|---|---|---|---|---|---|---|']
    for r in data['rows']:
        lines.append(f'|{r["sample"]}|{r["group"] or "—"}|{r["reach_mm"]:.2f}|{fmt(r["residual_mm"])}|'
                     f'{fmt([r["reprojection_px"]])}|{fmt([r["joint_delta_ms"]])}|{fmt(r["joints_deg"] or [None])}|')
    lines += ['', '### 与 XYZ 残差的 Pearson 相关系数', '',
              '少于 5 组或无变化时省略。关节按反馈角度计算，跨 ±180° 或多变量联动时慎读。相关性无法确认因果。', '']
    for k, v in data['correlations_xyz'].items():
        lines.append(f'- {k}  {fmt(v)}')
    for group, stats in data['repeats'].items():
        lines.append(f'- 重复组 {group} 共 {stats["samples"]} 次，固定板位置 RMS {stats["position_rms_mm"]:.3f} mm。')
    offset = data['implied_flange_T_tcp']
    if offset:
        lines += ['', '### MDH 与反馈的一致性', '',
                  '用 inv(FK_MDH(q)) @ base_T_end 估计法兰到 TCP 的固定变换。'
                  '请核对实际 TCP 配置。时差、坐标定义及反馈都可能影响结果，无法检验真实机械尺寸。',
                  f'平均平移（mm） {fmt(np.array(offset["mean_position_m"])*1000)}，'
                  f'平移 RMS {offset["position_rms_mm"]:.3f} mm，方向 RMS {offset["rotation_rms_deg"]:.4f}°。']
    return lines
