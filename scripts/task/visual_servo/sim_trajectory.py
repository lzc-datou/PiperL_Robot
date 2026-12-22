"""Virtual board offsets. Only simulation and its reference measurements use these."""
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

CONFIG = Path(__file__).with_name('config') / 'sim_trajectory.yaml'
AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')


def numbers(row, lengths):
    if (not isinstance(row, list) or len(row) not in lengths or
            not all(type(v) in (float, int) and np.isfinite(float(v)) for v in row)):
        raise ValueError(f'需要 {lengths} 个有限数值，收到 {row!r}')
    return row


def validate_profile(profile):
    if not isinstance(profile, dict) or profile.get('rotation_order', 'XYZ') not in ('XYZ', 'xyz'):
        raise ValueError('需要轨迹字典，rotation_order 只能为 XYZ 或 xyz')
    if 'sine' in profile:
        axes = profile['sine']
        if (set(profile) - {'sine', 'ramp_s', 'ramp_shape', 'rotation_order'} or not isinstance(axes, dict)
                or set(axes) - set(AXES)):
            raise ValueError('未知正弦参数或轴名')
        if profile.get('ramp_shape', 'linear') not in ('linear', 'cosine'):
            raise ValueError('相位速度过渡仅支持 linear 或 cosine')
        if numbers([profile.get('ramp_s', 0)], (1,))[0] < 0:
            raise ValueError('ramp_s 不能为负')
        for axis, row in axes.items():
            if numbers(row, (2, 3, 4))[1] < 0:
                raise ValueError(f'{axis} 频率不能为负')
    else:
        frames = profile.get('keyframes')
        if (set(profile) - {'keyframes', 'loop', 'rotation_order', 'blend_s'} or type(profile.get('loop')) is not bool
                or not isinstance(frames, list) or len(frames) < 2):
            raise ValueError('需要 sine 或至少两行 keyframes 和布尔值 loop')
        times = [numbers(row, (7,))[0] for row in frames]
        if times[0] != 0 or not np.all(np.diff(times) > 0):
            raise ValueError('关键帧时间须从 0 开始严格递增')
        if profile['loop'] and frames[0][1:] != frames[-1][1:]:
            raise ValueError('循环轨迹的首尾位姿须相同')
        if 'blend_s' in profile:
            blend = numbers([profile['blend_s']], (1,))[0]
            if (not 0 < blend <= min(np.diff(times)) or frames[0][1:] != frames[1][1:]
                    or frames[-1][1:] != frames[-2][1:]):
                raise ValueError('速度过渡需要首尾静止段，时长不能超过最短关键帧间隔')


@lru_cache(maxsize=1)
def load(path=CONFIG):
    """Read once per process, never on the frame clock."""
    field = ''
    try:
        cfg = yaml.safe_load(path.read_text())
        if not isinstance(cfg, dict) or set(cfg) != {'active', 'profiles', 'start_delay_s', 'continuous_wave'}:
            raise ValueError('需要 active、profiles、start_delay_s、continuous_wave')
        profiles = cfg['profiles']
        if (not isinstance(profiles, dict) or not isinstance(cfg['active'], str)
                or cfg['active'] not in profiles or 'legacy' not in profiles):
            raise ValueError('profiles 需包含 active 指定的轨迹和 legacy')
        if numbers([cfg['start_delay_s']], (1,))[0] < 0:
            raise ValueError('start_delay_s 不能为负')
        wave = cfg['continuous_wave']
        if (not isinstance(wave, dict) or set(wave) != {'amplitude_mm', 'cycles'}
                or type(wave['cycles']) is not int or wave['cycles'] < 1
                or numbers([wave['amplitude_mm']], (1,))[0] < 0):
            raise ValueError('continuous_wave 需要非负 amplitude_mm 和正整数 cycles')
        for name, profile in profiles.items():
            field = f' profiles.{name}'
            if not isinstance(name, str) or not name.strip():
                raise ValueError('轨迹名必须是非空字符串')
            validate_profile(profile)
        return cfg
    except (yaml.YAMLError, ValueError, OverflowError) as exc:
        raise ValueError(f'{path}{field}: {exc}') from exc


def scenario_name(cfg):
    data = load()
    name = cfg.get('sim_scenario', data['active'] if cfg.get('sim_dynamic_board') else 'legacy')
    if not isinstance(name, str) or name not in data['profiles']:
        raise ValueError(f'{CONFIG} 未定义轨迹 {name!r}')
    return name


def combined_rate(speed_mm_s, profile):
    """Scale a zero-phase sinusoid by its resultant board-centre peak, not TCP speed."""
    if type(speed_mm_s) not in (float, int) or not 50. <= speed_mm_s <= 150.:
        raise ValueError('板中心峰值速度要求 50–150 mm/s')
    axes = profile.get('sine', {})
    if any(len(axes.get(k, [])) != 2 for k in AXES[:3]):
        raise ValueError('峰速模式需要三个零初相位的正弦平移轴')
    peak = np.linalg.norm([2.*np.pi*np.prod(axes[k]) for k in AXES[:3]])
    if not np.isfinite(peak) or peak <= 0.:
        raise ValueError('板中心峰速无效')
    return float(speed_mm_s/peak)


def trial_duration(profile, cycles):
    """Cover a complete keyframe path and preserve the historical sine window."""
    end = profile['keyframes'][-1][0] if 'keyframes' in profile else 0.
    return max(8., end)*cycles


def offset_at(t, profile):
    t = max(0., t)
    if 'sine' in profile:
        ramp = profile.get('ramp_s', 0.)
        if t < ramp and profile.get('ramp_shape') == 'cosine':
            elapsed = .5*(t-ramp/np.pi*np.sin(np.pi*t/ramp))
        else:
            elapsed = .5*t*t/ramp if t < ramp else t-.5*ramp
        pose = np.zeros(6)
        for axis, row in profile['sine'].items():
            amplitude, hz, phase, bias = (row + [0., 0.])[:4]
            pose[AXES.index(axis)] = bias + amplitude*np.sin(2*np.pi*hz*elapsed + np.deg2rad(phase))
    else:
        frames = np.asarray(profile['keyframes'], dtype=float)
        if profile['loop']:
            t %= frames[-1, 0]
        pose = np.array([np.interp(t, frames[:, 0], col) for col in frames.T[1:]])
        if 'blend_s' in profile:
            width = profile['blend_s']
            for i in range(1, len(frames)-1):
                u = (t-frames[i, 0])/width+.5
                if 0. < u < 1.:
                    delta = np.diff(frames[i-1:i+2], axis=0)
                    v0, v1 = delta[:, 1:]/delta[:, :1]
                    arc = .5*width*(u-np.sin(np.pi*u)/np.pi)
                    pose = frames[i, 1:]+width*(u-.5)*v0+arc*(v1-v0)
                    break
    result = np.eye(4)
    result[:3, 3] = pose[:3] / 1000.
    result[:3, :3] = Rotation.from_euler(profile.get('rotation_order', 'XYZ'), pose[3:], degrees=True).as_matrix()
    return result


def demo_offset(t, *, dynamic=False, scenario=None):
    data = load()
    name = (scenario or data['active']) if dynamic else 'legacy'
    return offset_at(t, data['profiles'][name])
