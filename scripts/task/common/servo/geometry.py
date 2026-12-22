"""Rigid transforms and directional soft limits."""
import numpy as np
from scipy.spatial.transform import Rotation


def cross3(a, b):
    """Cross product for two individual 3-vectors in the servo loop."""
    return np.array((a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]))


def matrix(pose):
    p = np.asarray(pose, dtype=float)
    if p.shape != (7,) or not np.isfinite(p).all() or abs(np.linalg.norm(p[3:]) - 1) > .01:
        raise ValueError('位姿或四元数无效')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(p[3:]).as_matrix()
    transform[:3, 3] = p[:3]
    return transform


def pose7(transform):
    return np.concatenate((transform[:3, 3], Rotation.from_matrix(transform[:3, :3]).as_quat()))


def joint_boundary(q, lower, upper, margin, velocity=None, horizon=0.):
    """Report every limiting face. At a soft edge a first step must point inward."""
    blocked = []
    for i, (position, low, high) in enumerate(zip(q, lower+margin, upper-margin)):
        speed = velocity[i] if velocity is not None else 0.
        if velocity is not None and speed == 0.:
            continue
        if position + min(0., speed)*horizon <= low and speed <= 0:
            blocked.append(f'J{i+1} 下限')
        if position + max(0., speed)*horizon >= high and speed >= 0:
            blocked.append(f'J{i+1} 上限')
    return '、'.join(blocked)
