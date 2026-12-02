"""TCP geometry. Metres, rotation matrices and ROS-order quaternions."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.pose import rpy_deg_from_quaternion
from scripts.task.common.schema import quaternion, vector


AXIS_MIN_TRAVEL_M = 0.010
AXIS_MAX_TURN_DEG = 0.30


def pose_components(sample):
    rotation = Rotation.from_quat(quaternion(sample.get('orientation_xyzw'), '法兰四元数'))
    position = np.array(vector(sample.get('position_m'), 3, '法兰位置'))
    return rotation.as_matrix(), position


@dataclass(frozen=True)
class Pivot:
    flange_point: np.ndarray
    base_point: np.ndarray
    singular_values: np.ndarray
    condition_number: float


def fit_pivot(samples):
    if len(samples) < 3:
        raise ValueError('固定点求解至少需要 3 个不同姿态，建议记录 4 个')
    rotations, positions = (np.stack(items) for items in zip(*map(pose_components, samples)))
    mean_rotation, mean_position = rotations.mean(axis=0), positions.mean(axis=0)
    a = (rotations - mean_rotation).reshape(-1, 3)
    b = (mean_position - positions).reshape(-1)
    point, _, rank, singular = np.linalg.lstsq(a, b, rcond=None)
    if rank < 3:
        raise ValueError(f'固定点约束秩为 {rank}/3，请沿另一个轴倾斜后重新接触同一点')
    return Pivot(point, mean_rotation @ point + mean_position,
                 singular / math.sqrt(len(samples)), float(singular[0] / singular[-1]))


def base_point(sample, flange_point):
    rotation, translation = pose_components(sample)
    return translation + rotation @ flange_point


def point_errors(samples, flange_point, reference=None):
    if not samples:
        return None
    points = np.stack([base_point(sample, flange_point) for sample in samples])
    if reference is None:
        if len(samples) < 2:
            return None
        reference = points.mean(axis=0)
    distances = np.linalg.norm(points - reference, axis=1) * 1000.0
    return {
        'reference_in_base_m': reference.tolist(),
        'rms_mm': float(np.sqrt(np.mean(distances ** 2))),
        'max_mm': float(distances.max()),
        'per_sample_mm': {sample['id']: float(distance) for sample, distance in zip(samples, distances)},
    }


def right_handed(z_direction, x_hint):
    """Keep +Z and project the +X reference into its normal plane."""
    z = np.asarray(z_direction, dtype=float)
    x = np.asarray(x_hint, dtype=float)
    z_length, x_length = np.linalg.norm(z), np.linalg.norm(x)
    if min(z_length, x_length) < 1e-9 or not np.isfinite([z_length, x_length]).all():
        raise ValueError('请输入两个非零的有限方向')
    z, x = z / z_length, x / x_length
    cosine = float(np.clip(np.dot(x, z), -1.0, 1.0))
    projected_x = x - cosine * z
    length = np.linalg.norm(projected_x)
    if length < math.sin(math.radians(5.0)):
        raise ValueError('两个方向近似平行，请重新定义 +X 参考方向')
    x = projected_x / length
    matrix = np.column_stack((x, np.cross(z, x), z))
    return matrix, math.degrees(math.acos(cosine))


def check_axis_move(reference, endpoint):
    start_rotation, start_position = pose_components(reference)
    end_rotation, end_position = pose_components(endpoint)
    turn = math.degrees(Rotation.from_matrix(start_rotation.T @ end_rotation).magnitude())
    travel = float(np.linalg.norm(end_position - start_position))
    if turn > AXIS_MAX_TURN_DEG:
        raise ValueError(f'法兰朝向较起点变化 {turn:.2f}°，请保持朝向后再记录')
    if travel < AXIS_MIN_TRAVEL_M:
        raise ValueError(f'从方向起点至少平移 {AXIS_MIN_TRAVEL_M * 1000:g} mm 后再记录')
    return turn, travel


def rotation_from_moves(reference, along_z, along_x):
    ref, origin = pose_components(reference)
    turn_z, travel_z = check_axis_move(reference, along_z)
    turn_x, travel_x = check_axis_move(reference, along_x)
    # With a constant flange attitude the displacement of any tool point
    # equals the displacement of the flange origin.
    directions, angle = right_handed(pose_components(along_z)[1] - origin,
                                     pose_components(along_x)[1] - origin)
    return ref.T @ directions, {
        'input_angle_deg': angle,
        'z_travel_mm': travel_z * 1000.0, 'x_travel_mm': travel_x * 1000.0,
        'z_attitude_change_deg': turn_z, 'x_attitude_change_deg': turn_x,
    }


def moveit_offset(profile):
    """XYZ in metres, extrinsic XYZ RPY in radians."""
    position = vector(profile.get('position_m'), 3, 'TCP position_m')
    xyzw = quaternion(profile.get('orientation_xyzw'), 'TCP orientation_xyzw')
    return position + [math.radians(value) for value in rpy_deg_from_quaternion(xyzw)]
