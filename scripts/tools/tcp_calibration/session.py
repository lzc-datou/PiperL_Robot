"""Calibration records, repeatable solving and atomic local storage."""
from datetime import datetime
import fcntl
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile
from uuid import uuid4
from zoneinfo import ZoneInfo

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from scripts.task.common.pose import orientation_error_rad, quaternion_from_rpy_deg
from scripts.task.common.schema import quaternion, vector
from .solver import (check_axis_move, fit_pivot, moveit_offset, point_errors, pose_components,
                     right_handed, rotation_from_moves)


RESULT_ROOT = Path(__file__).resolve().with_name('results')
BASE, FLANGE = 'base_link', 'link6'
POSITIONS = ('fixed_point', 'reference_offset', 'measured')
ORIENTATIONS = ('axis_moves', 'flange_axes', 'quaternion', 'rpy', 'axes_flange', 'axes_base', 'axis_points')
SAMPLE_KINDS = ('fit', 'verify', 'reference', 'axis_z', 'axis_x')


def date_now():
    return datetime.now(ZoneInfo('Asia/Shanghai'))


def new_document(tool_id, name):
    if not isinstance(tool_id, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', tool_id):
        raise ValueError('工具 ID 需要以英文字母或数字开头，可含下划线和短横线')
    if not isinstance(name, str) or not name.strip():
        raise ValueError('请输入工具名称')
    return {
        'version': 1, 'tool_id': tool_id, 'name': name.strip(), 'arm_type': 'piper_l',
        'base_frame': BASE, 'parent_frame': FLANGE, 'created_at': date_now().isoformat(),
        'position': {'mode': 'fixed_point'}, 'orientation': {'mode': 'axis_moves'},
        'capture_source': None, 'axis_reference_id': None, 'samples': [], 'result': None,
    }


def load_yaml(path):
    try:
        value = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ValueError(f'无法解析 YAML 文件 {path}') from exc
    if not isinstance(value, dict):
        raise ValueError('文件内容需要是 YAML 映射')
    return value


def read_session(path):
    data = load_yaml(path)
    if (type(data.get('version')) is not int or data['version'] != 1
            or (data.get('arm_type'), data.get('base_frame'), data.get('parent_frame')) != ('piper_l', BASE, FLANGE)):
        raise ValueError('需要 PiPER-L 标定会话，参考系为 base_link 和 link6')
    new_document(data.get('tool_id'), data.get('name'))
    for field, allowed in (('position', POSITIONS), ('orientation', ORIENTATIONS)):
        if not isinstance(data.get(field), dict) or data[field].get('mode') not in allowed:
            raise ValueError(f'会话 {field} 方法无效')
    if not isinstance(data.get('samples'), list):
        raise ValueError('会话缺少样本列表')
    ids = set()
    for sample in data['samples']:
        if (not isinstance(sample, dict) or sample.get('kind') not in SAMPLE_KINDS
                or not isinstance(sample.get('id'), str) or not sample['id'] or sample['id'] in ids
                or type(sample.get('stamp_ns')) is not int or sample['stamp_ns'] <= 0):
            raise ValueError('会话样本有缺失或重复的 ID，或样本时间和类型无效')
        pose_components(sample)
        ids.add(sample['id'])
    return data


def atomic_yaml(path, data):
    path = Path(path)
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            yaml.safe_dump(data, stream, allow_unicode=True, sort_keys=False)
            stream.flush()
            os.fsync(stream.fileno())
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


class SessionFile:
    """One writer per session. A write replaces the whole valid snapshot."""

    def __init__(self, path):
        self.path = Path(path).resolve()
        self.lock = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self.close()
            raise ValueError('该会话已在另一个标定窗口打开') from exc
        except OSError:
            self.close()
            raise

    @classmethod
    def create(cls, document, root=RESULT_ROOT):
        now = date_now().strftime('%Y%m%d_%H%M%S_%f')
        folder = Path(root) / document['tool_id'] / f'{now}_{uuid4().hex[:6]}'
        folder.mkdir(parents=True)
        file = cls(folder / 'session.yaml')
        try:
            file.save(document)
        except Exception:
            file.close()
            raise
        return file

    def save(self, document):
        if self.lock is None:
            raise ValueError('标定会话已关闭')
        atomic_yaml(self.path, document)

    def close(self):
        if self.lock is not None:
            os.close(self.lock)
            self.lock = None


def samples_of(document, kind):
    return [sample for sample in document['samples'] if sample['kind'] == kind]


def reference_sample(document):
    key = document.get('axis_reference_id')
    if key is not None:
        return next((sample for sample in document['samples'] if sample['id'] == key), None)
    fits = samples_of(document, 'fit')
    return fits[min(3, len(fits) - 1)] if fits else None


def add_sample(document, kind, measurement, source):
    previous = document.get('capture_source')
    if previous is not None and previous != source:
        raise ValueError('反馈源或机器人模型已改变，请使用原采样源或新建会话')
    sample = {**measurement, 'id': uuid4().hex, 'kind': kind}
    if any(item['stamp_ns'] == sample['stamp_ns'] for item in document['samples']):
        raise ValueError('这条反馈已经记录，请等待新的反馈')
    if kind in ('axis_z', 'axis_x'):
        reference = reference_sample(document)
        if reference is None:
            raise ValueError('请先保存固定点姿态或记录一个方向起点')
        check_axis_move(reference, sample)
        document['axis_reference_id'] = sample['reference_id'] = reference['id']
        document['samples'] = [item for item in document['samples'] if item['kind'] != kind]
    document['samples'].append(sample)
    if kind == 'reference':
        document['axis_reference_id'] = sample['id']
    document['capture_source'] = source
    document['result'] = None


def _orientation(document):
    choice = document['orientation']
    mode = choice['mode']
    if mode == 'flange_axes':
        return np.eye(3), None
    if mode == 'quaternion':
        return Rotation.from_quat(quaternion(choice.get('orientation_xyzw'))).as_matrix(), None
    if mode == 'rpy':
        rpy = vector(choice.get('rpy_deg'), 3, '工具 RPY（度）')
        return Rotation.from_quat(quaternion_from_rpy_deg(rpy)).as_matrix(), None

    reference = reference_sample(document)
    if mode == 'axis_moves':
        if reference is None:
            raise ValueError('请记录方向起点和 +Z、+X 平移')
        moves = [samples_of(document, kind) for kind in ('axis_z', 'axis_x')]
        if any(len(items) != 1 or items[0].get('reference_id') != reference['id'] for items in moves):
            raise ValueError('请使用当前方向起点记录或重采 +Z 和 +X 平移')
        rotation, quality = rotation_from_moves(reference, moves[0][0], moves[1][0])
        return rotation, {**quality, 'reference_sample_id': reference['id']}

    if mode == 'axis_points':
        a = np.array(vector(choice.get('near_point_m'), 3, '近侧基准点'))
        b = np.array(vector(choice.get('far_point_m'), 3, '远侧基准点'))
        z = b - a
    else:
        z = vector(choice.get('z_direction'), 3, '+Z 方向')
    x = vector(choice.get('x_direction'), 3, '+X 参考方向')
    rotation, angle = right_handed(z, x)
    quality = {'input_angle_deg': angle}
    if mode == 'axes_base':
        if reference is None:
            raise ValueError('请记录测得基座方向时的法兰参考姿态')
        rotation = pose_components(reference)[0].T @ rotation
        quality['reference_sample_id'] = reference['id']
    return rotation, quality


def calculate(document):
    position = document['position']
    method = position['mode']
    fits, checks = (samples_of(document, kind) for kind in ('fit', 'verify'))
    pivot = None if method == 'measured' else fit_pivot(fits)
    rotation, orientation_quality = _orientation(document)
    fitting = None
    warnings = []
    if pivot is not None:
        reference = final = pivot.flange_point
        fitting = point_errors(fits, reference, pivot.base_point)
        fitting.update(rank=3, singular_values_normalized=pivot.singular_values.tolist(),
                       condition_number=pivot.condition_number,
                       flange_reference_m=reference.tolist())
        if pivot.singular_values[-1] < 0.03:
            warnings.append('姿态分布较弱，建议增加从另一方向倾斜的样本')
        if method == 'reference_offset':
            offset = vector(position.get('reference_in_tool_m'), 3, '参考点在工具中的位置')
            final = reference - rotation @ offset
    else:
        reference = final = np.array(vector(position.get('position_m'), 3, '外测 TCP 位置'))

    verification = point_errors(checks, reference, pivot.base_point if pivot else None)
    if verification is not None:
        verification['basis'] = 'fitted_pivot' if pivot else 'verification_mean'
    if orientation_quality and abs(orientation_quality.get('input_angle_deg', 90.0) - 90.0) > 5.0:
        warnings.append('输入方向与垂直偏差较大，已沿 +Z 正交化，请复核 +X 基准')
    profile = {
        'version': 1, 'tool_id': document['tool_id'], 'name': document['name'],
        'arm_type': 'piper_l', 'parent_frame': FLANGE, 'position_m': final.tolist(),
        'orientation_xyzw': Rotation.from_matrix(rotation).as_quat().tolist(),
        'position_source': method, 'orientation_source': document['orientation']['mode'],
    }
    return {
        'profile': profile, 'tcp_offset': moveit_offset(profile), 'fitting': fitting,
        'orientation_quality': orientation_quality, 'verification': verification,
        'verification_samples': len(checks), 'warnings': warnings,
    }


def profile_from_file(path):
    data = load_yaml(path)
    if 'samples' in data:
        result = data.get('result')
        if not isinstance(result, dict) or not isinstance(result.get('profile'), dict):
            raise ValueError('该会话没有已求出的结果')
        data = result['profile']
    if data.get('parent_frame') != FLANGE or data.get('arm_type', 'piper_l') != 'piper_l':
        raise ValueError('输入工具的参考系需要是 PiPER-L 法兰 link6')
    result = dict(data, position_m=vector(data.get('position_m'), 3, '外测 position_m'))
    xyzw = quaternion(data['orientation_xyzw']) if 'orientation_xyzw' in data else None
    if 'rpy_deg' in data:
        from_rpy = quaternion_from_rpy_deg(vector(data['rpy_deg'], 3, '外测 rpy_deg'))
        if xyzw is not None and orientation_error_rad(xyzw, from_rpy) > np.deg2rad(0.001):
            raise ValueError('导入的四元数与 RPY 朝向不一致')
        xyzw = from_rpy if xyzw is None else xyzw
    if xyzw is None:
        raise ValueError('外测工具应提供 orientation_xyzw 或 rpy_deg')
    result['orientation_xyzw'] = xyzw
    return result
