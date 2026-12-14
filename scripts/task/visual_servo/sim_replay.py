"""Offline extraction and simulation-only perturbations, in camera coordinates."""
from collections import deque
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

TRACE = Path(__file__).with_name('config')/'d405_residuals.csv'


def extract(still, moving, start, seconds):
    """Static observations include calibration/feedback error, not sensor noise alone."""
    cfg = json.loads((still/'configuration.json').read_text())
    with (still/'tracking.jsonl').open() as source:
        frames = [x for x in map(json.loads, source) if x.get('event') == 'trial_observation'
                  and x.get('active') and x.get('raw_normal') and start <= x['stamp'] < start+seconds]
    if len(frames) < 30 or len({(x['generation'], x['target_id']) for x in frames}) != 1:
        raise ValueError('需要同一目标、同一次跟踪的至少 30 帧静止记录')
    rotation = (Rotation.from_quat([x['tcp_pose'][3:] for x in frames]).as_matrix()
                @ np.asarray(cfg['extrinsic']['work_tcp_T_camera'])[:3, :3])
    center = np.array([x['raw_center_m'] for x in frames])
    normal = np.array([x['raw_normal'] for x in frames])
    axis = normal.mean(0)
    axis /= np.linalg.norm(axis)
    swing = np.cross(axis, normal)
    swing *= (np.arccos(np.clip(normal @ axis, -1., 1.)) / np.maximum(
        np.linalg.norm(swing, axis=1), 1e-12))[:, None]
    with (moving/'tracking.jsonl').open() as source:
        delays = [x['exposure_to_command_s']-x['receive_to_approval_s']-x['approval_to_command_s']
                  for x in map(json.loads, source) if x.get('event') == 'tracked_command']
    delays = np.array([t for t in delays if .005 < t < .22])
    if len(delays) < len(frames):
        raise ValueError('视觉时延样本不足')
    return np.column_stack([np.einsum('nji,nj->ni', rotation, x) for x in
                            (center-center.mean(0), swing)] + [delays[:len(frames)]])


def validate(opts):
    limits = dict(noise_scale=3., processing_ms=100., drop_probability=.5,
                  rgb_depth_skew_ms=12., depth_step_mm=2., depth_holes=.3)
    if not isinstance(opts, dict) or set(opts) != set(limits) | {'seed', 'joint_extra_ms'}:
        raise ValueError('sim_replay 参数不完整或包含未知字段')
    if type(opts['seed']) is not int or opts['seed'] < 0:
        raise ValueError('sim_replay.seed 需要非负整数')
    for name, limit in limits.items():
        if type(opts[name]) not in (int, float) or not 0 <= opts[name] <= limit:
            raise ValueError(f'sim_replay.{name} 超出范围')
    lag = opts['joint_extra_ms']
    if not isinstance(lag, list) or len(lag) != 6 or any(
            type(x) not in (float, int) or not 0 <= x <= 80 for x in lag):
        raise ValueError('joint_extra_ms 需要六轴 0–80 ms 增量')


class SensorReplay:
    """Replay correlated observations before detection, never on the control reference."""
    def __init__(self, opts):
        validate(opts)
        self.opts = opts
        self.trace = np.loadtxt(TRACE, delimiter=',', ndmin=2)
        if self.trace.shape[1] != 7 or not np.isfinite(self.trace).all():
            raise ValueError('Invalid replay data')
        self.rng = np.random.default_rng(opts['seed'])
        self.pending = deque(maxlen=8)
        self.origin = None
        self.previous = None

    def capture(self, stamp, pose):
        if self.origin is None:
            self.origin = stamp
        row = self.trace[round((stamp-self.origin)*30) % len(self.trace)]
        offset = row[:6]*self.opts['noise_scale']
        observed = pose.copy()
        observed[:3, 3] += offset[:3]
        # The fitted depth slope jitters without rotating the printed RGB pattern.
        depth = observed.copy()
        depth[:3, :3] = Rotation.from_rotvec(offset[3:]).as_matrix() @ pose[:3, :3]
        if self.previous is not None:
            t, old = self.previous
            if 0 < stamp-t < .1:
                w = min(1., .001*self.opts['rgb_depth_skew_ms']/(stamp-t))
                depth[:3, 3] += w*(old[:3, 3]-pose[:3, 3])
                turn = Rotation.from_matrix(old[:3, :3] @ pose[:3, :3].T).as_rotvec()
                depth[:3, :3] = Rotation.from_rotvec(w*turn).as_matrix() @ depth[:3, :3]
        self.previous = stamp, pose.copy()
        ready = stamp + max(0., row[6]-.001*self.opts['processing_ms'])
        return observed, depth, ready, self.rng.random() < self.opts['drop_probability']

    def degrade(self, depth):
        region = depth > 0
        pixels = depth[region]
        step = self.opts['depth_step_mm']*.001
        if step:
            pixels = np.rint(pixels/step)*step
        if self.opts['depth_holes']:
            pixels[self.rng.random(len(pixels)) < self.opts['depth_holes']] = 0.
        depth[region] = pixels

    def pop_ready(self, now):
        # Newer exposures supersede late frames, including reordered arrivals.
        for i in reversed(range(len(self.pending))):
            if self.pending[i][0] <= now:
                for _ in range(i+1):
                    _, frame = self.pending.popleft()
                return frame


class JointResponse:
    """Fractional per-axis incremental lag relative to the existing mock plant."""
    def __init__(self, extra_ms):
        self.delay = np.asarray(extra_ms)*.001
        self.history = deque(maxlen=64)

    def sample(self, stamp, q):
        if self.history and not 0 < stamp-self.history[-1][0] < .1:
            self.history.clear()
        self.history.append((stamp, np.asarray(q).copy()))
        while len(self.history) > 2 and self.history[1][0] < stamp-max(self.delay):
            self.history.popleft()
        t, positions = zip(*self.history)
        return np.array([np.interp(stamp-d, t, x) for d, x in zip(self.delay, np.asarray(positions).T)])


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('still', type=Path)
    parser.add_argument('moving', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--seconds', type=float, default=9.)
    args = parser.parse_args()
    np.savetxt(args.output, extract(args.still, args.moving, args.start, args.seconds),
               delimiter=',', fmt='%.9g', header='dx_m,dy_m,dz_m,rx_rad,ry_rad,rz_rad,arrival_s')
