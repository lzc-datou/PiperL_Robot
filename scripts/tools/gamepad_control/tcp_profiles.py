"""Named flange-relative tool poses shared by the gamepad UI and backend."""
from dataclasses import dataclass, replace
import fcntl
import math
import os
from pathlib import Path
import tempfile

import yaml


TCP_PROFILES_PATH = Path(__file__).parent / 'config/tcp_profiles.yaml'
CONFIGURED_TCP_NAME = '启动配置 TCP'


def _triple(values):
    if (not isinstance(values, (list, tuple)) or len(values) != 3 or
            any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in values)):
        raise ValueError('TCP 的 XYZ 和 RPY 分别需要三个有限数值')
    return tuple(float(v) for v in values)


@dataclass(frozen=True)
class TcpProfile:
    name: str
    position_m: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError('请输入 TCP 名称')
        object.__setattr__(self, 'name', self.name.strip())
        object.__setattr__(self, 'position_m', _triple(self.position_m))
        object.__setattr__(self, 'rpy_deg', _triple(self.rpy_deg))

    def as_dict(self):
        return {'name': self.name, 'position_m': list(self.position_m), 'rpy_deg': list(self.rpy_deg)}

    def model_offset(self):
        return self.position_m + tuple(map(math.radians, self.rpy_deg))


FLANGE_TCP = TcpProfile('法兰中心（默认）', (0.,)*3, (0.,)*3)
_BUILTIN_NAMES = {FLANGE_TCP.name.casefold(), CONFIGURED_TCP_NAME.casefold()}


class TcpProfileExists(ValueError):
    def __init__(self, existing):
        super().__init__('已有同名 TCP，请使用另一个名称')
        self.existing = existing


def builtin_tcp_profiles(offset):
    profiles = (FLANGE_TCP,)
    if any(offset):
        profiles += (TcpProfile(CONFIGURED_TCP_NAME, tuple(offset[:3]), tuple(map(math.degrees, offset[3:]))),)
    return profiles


def load_tcp_profiles(path=TCP_PROFILES_PATH):
    path = Path(path)
    try:
        with path.open(encoding='utf-8') as stream:
            document = yaml.safe_load(stream)
    except FileNotFoundError:
        return ()
    except yaml.YAMLError as exc:
        raise ValueError(f'TCP 配置格式错误：{path}') from exc
    if document is None:
        return ()
    if not isinstance(document, dict) or not isinstance(document.get('profiles'), list):
        raise ValueError(f'TCP 配置需要 profiles 列表：{path}')
    try:
        profiles = tuple(TcpProfile(**entry) for entry in document['profiles'])
    except TypeError as exc:
        raise ValueError('TCP 记录需要 name、position_m 和 rpy_deg') from exc
    names = {profile.name.casefold() for profile in profiles}
    if len(names) != len(profiles) or names & _BUILTIN_NAMES:
        raise ValueError('TCP 名称重复或与内置名称冲突')
    return profiles


def save_tcp_profile(profile, path=TCP_PROFILES_PATH, *, replace_existing=None):
    """Save atomically. An overwrite requires the entry seen before confirmation."""
    path = Path(path)
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        profiles = load_tcp_profiles(path)
        key = profile.name.casefold()
        if key in _BUILTIN_NAMES:
            raise ValueError('TCP 名称与内置名称冲突，请使用另一个名称')
        existing = next((item for item in profiles if item.name.casefold() == key), None)
        if replace_existing is not None and existing != replace_existing:
            raise ValueError('原有 TCP 已变化，请重新添加并确认')
        if existing is None:
            profiles += (profile,)
        elif replace_existing is None:
            raise TcpProfileExists(existing)
        else:
            updated = replace(profile, name=existing.name)
            profiles = tuple(updated if item == existing else item for item in profiles)
        write_yaml_atomic(path, {'profiles': [item.as_dict() for item in profiles]})
        return profiles
    finally:
        os.close(directory)


def write_yaml_atomic(path, document):
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)
            stream.flush()
            os.fsync(stream.fileno())
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
