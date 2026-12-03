"""Stationary work-object frames defined by three measured TCP positions in base_link."""
from dataclasses import dataclass
import fcntl
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .tcp_profiles import write_yaml_atomic

WORKFRAMES_PATH = Path(__file__).parent / 'config/workframes.yaml'


@dataclass(frozen=True)
class WorkFrame:
    name: str
    origin_m: tuple
    x_point_m: tuple
    xy_point_m: tuple

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip() or len(self.name) > 60:
            raise ValueError('请填写 1 至 60 个字符的工件名称')
        object.__setattr__(self, 'name', self.name.strip())
        for key in ('origin_m', 'x_point_m', 'xy_point_m'):
            point = np.asarray(getattr(self, key), dtype=float)
            if point.shape != (3,) or not np.isfinite(point).all():
                raise ValueError('工件标定点需要三个有限的米制坐标')
            object.__setattr__(self, key, tuple(map(float, point)))
        self.rotation()

    def rotation(self):
        x = np.subtract(self.x_point_m, self.origin_m)
        xy = np.subtract(self.xy_point_m, self.origin_m)
        if min(np.linalg.norm(x), np.linalg.norm(xy)) < .001:
            raise ValueError('标定点与原点的间距须至少 1 mm')
        x /= np.linalg.norm(x)
        z = np.cross(x, xy)
        if np.linalg.norm(z) < max(.001, .05 * np.linalg.norm(xy)):
            raise ValueError('三个标定点太近或接近共线，请将平面点移向 +Y 一侧')
        z /= np.linalg.norm(z)
        return np.column_stack((x, np.cross(z, x), z))

    def as_dict(self):
        return dict(name=self.name, origin_m=list(self.origin_m), x_point_m=list(self.x_point_m),
                    xy_point_m=list(self.xy_point_m))

    def description(self):
        angles = Rotation.from_matrix(self.rotation()).as_euler('xyz', degrees=True)
        xyz = '  '.join(f'{v*1000:.1f}' for v in self.origin_m)
        rpy = '  '.join(f'{v:.2f}' for v in angles)
        return f'原点（mm）  {xyz}\nRPY（°）  {rpy}'


def load_workframes(path=WORKFRAMES_PATH):
    try:
        document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        return ()
    except yaml.YAMLError as exc:
        raise ValueError('工件坐标系 YAML 格式错误') from exc
    if not isinstance(document, dict) or not isinstance(document.get('frames'), list):
        raise ValueError('工件坐标系配置需要 frames 列表')
    try:
        frames = tuple(WorkFrame(**entry) for entry in document['frames'])
    except (TypeError, OverflowError) as exc:
        raise ValueError('工件坐标系记录需要名称、原点、X 点和 XY 平面点') from exc
    if len({item.name.casefold() for item in frames}) != len(frames):
        raise ValueError('工件名称重复')
    return frames


def save_workframe(frame, path=WORKFRAMES_PATH):
    path = Path(path)
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        frames = load_workframes(path)
        if any(item.name.casefold() == frame.name.casefold() for item in frames):
            raise ValueError('已有同名工件，请另取名称')
        write_yaml_atomic(path, {'frames': [item.as_dict() for item in (*frames, frame)]})
    finally:
        os.close(directory)
