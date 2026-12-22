"""Persistent joint poses, separated by hardware environment."""
from dataclasses import asdict, dataclass
import fcntl
import math
import os
import re

import yaml
from .tcp_profiles import write_yaml_atomic


@dataclass(frozen=True)
class TeachPoint:
    name: str
    joints_rad: tuple
    recorded_at: str

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip() or len(self.name.strip()) > 60:
            raise ValueError('点位名称需要 1 至 60 个字符')
        if (not isinstance(self.joints_rad, (list, tuple)) or len(self.joints_rad) != 6 or
                not all(type(v) in (int, float) and math.isfinite(v) for v in self.joints_rad)):
            raise ValueError('示教点需要六个有效的关节角')
        if not isinstance(self.recorded_at, str) or not self.recorded_at:
            raise ValueError('示教点缺少记录时间')
        object.__setattr__(self, 'name', self.name.strip())
        object.__setattr__(self, 'joints_rad', tuple(self.joints_rad))


def _catalog(path):
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        data = {'real': [], 'sim': []}
    except yaml.YAMLError as exc:
        raise ValueError('示教点 YAML 格式错误') from exc
    if not isinstance(data, dict) or set(data) != {'real', 'sim'}:
        raise ValueError('示教点文件需要 real 与 sim 两组记录')
    try:
        for key, rows in data.items():
            if not isinstance(rows, list):
                raise ValueError('点位组格式错误')
            data[key] = [TeachPoint(**row) for row in rows]
            if len({p.name.casefold() for p in data[key]}) != len(rows):
                raise ValueError('示教点名称重复')
    except TypeError as exc:
        raise ValueError('示教点记录格式错误') from exc
    return data


def load_points(path, mode):
    return _catalog(path)[mode]


def update_point(path, mode, old, new):
    """Compare with the record the operator saw before replacing it."""
    if old is None and new is None:
        raise ValueError('请选择示教点')
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        catalog = _catalog(path)
        rows = catalog[mode]
        if old is not None and old not in rows:
            raise ValueError('记录已变化，请重新选择点位')
        if new and any(p != old and p.name.casefold() == new.name.casefold() for p in rows):
            raise ValueError('同名点位已存在')
        if old is None:
            rows.append(new)
        elif new is None:
            rows.remove(old)
        else:
            rows[rows.index(old)] = new
        write_yaml_atomic(path, {key: [asdict(p) for p in items] for key, items in catalog.items()})
    finally:
        os.close(fd)


def degree_fields(text):
    """Split a pasted J1–J6 row without silently skipping malformed values."""
    text = text.strip().replace('−', '-').replace('，', ',')
    if text.startswith('[') and text.endswith(']'):
        text = text[1:-1].strip()
    text = re.sub(r'(?<=\d)\s*°', '', text)
    fields = re.split(r'\s*[,;；]\s*|\s+', text)
    if len(fields) != 6:
        raise ValueError('请按 J1 到 J6 顺序粘贴六个角度，用逗号、空格或换行分隔')
    for index, field in enumerate(fields):
        degree_value(field, index)
    return fields


def degree_value(text, index):
    value = text.strip().replace('−', '-').removesuffix('°').strip()
    if not re.fullmatch(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)', value) or not math.isfinite(float(value)):
        raise ValueError(f'J{index+1} 请输入有效的角度数值')
    return math.radians(float(value))
