"""Reject motion, thermal/current transients, duplicate feedback and repeated poses."""

from collections import Counter, deque
import math

import numpy as np

from .model import vector

WINDOW = 1.20
SETTLE = 0.35
MAX_GAP = 0.035
MIN_FRAMES = 50
ANGLE_SPAN = math.radians(0.15)
SPEED_LIMIT = 0.05
CURRENT_SPAN = 0.10
MERGE_RAD = math.radians(3.0)


class Stationary:
    """One candidate per stable hold. The caller also deduplicates across visits."""

    def __init__(self):
        self.buf = deque()
        self.last = None
        self.anchor = None
        self.counts = Counter()
        self.status = '等待完整反馈'
        self.next_eval = 0.0

    def clear(self, reason):
        self.buf.clear()
        self.anchor = None
        self.last = None
        self.next_eval = 0.0
        self.status = reason
        self.counts[reason] += 1

    def update(self, row):
        if not row['valid']:
            self.clear(row['reason'] or '无效反馈')
            return
        t, mode = float(row['t']), row['mode']
        if not math.isfinite(t) or mode not in (1, 6):
            self.clear('需要位置保持或 MIT 模式')
            return
        if self.last is not None:
            dt = t - self.last[0]
            if dt <= 0:
                self.clear('重复或逆序时间戳')
                return
            if dt > MAX_GAP or self.last[1] != mode:
                self.clear('反馈断档或模式切换')
        self.last = (t, mode)
        q, current, speed = (vector(row[k], 6) for k in ('q', 'current', 'speed'))
        if self.anchor is not None:
            if np.max(np.abs(q - self.anchor)) < MERGE_RAD:
                self.status = '已记录，等待新姿态'
                return
            self.anchor = None
        if max(abs(speed)) > 0.15:
            self.clear('电机仍在运动')
            return
        self.buf.append((t, q, current, np.abs(speed)))
        while len(self.buf) > 1 and self.buf[1][0] <= t - WINDOW:
            self.buf.popleft()
        if t - self.buf[0][0] < WINDOW:
            self.status = '等待连续静止'
            return
        if t < self.next_eval:
            return
        self.next_eval = t + 0.1
        pose = self.measure(mode)
        if pose is None:
            self.counts[self.status] += 1
            return
        self.anchor = np.array(pose['q'])
        self.buf.clear()
        self.status = '已记录，等待新姿态'
        self.counts['静止段'] += 1
        return pose

    def measure(self, mode):
        if np.ptp([v[1] for v in self.buf], axis=0).max() > ANGLE_SPAN:
            self.status = '关节角未稳定'
            return
        tail = [v for v in self.buf if v[0] - self.buf[0][0] >= SETTLE]
        if len(tail) < MIN_FRAMES:
            self.status = '反馈频率不足'
            return
        speed = np.percentile([v[3] for v in tail], 95, axis=0)
        if speed.max() > SPEED_LIMIT:
            self.status = '电机速度未稳定'
            return
        current = np.array([v[2] for v in tail])
        med = np.median(current, axis=0)
        span = np.ptp(np.percentile(current, [5, 95], axis=0), axis=0)
        if span.max() > CURRENT_SPAN:
            self.status = '电流未稳定'
            return
        if max(abs(med)) < 0.08:
            self.status = '未观察到有效保持电流'
            return
        return dict(
            start_s=tail[0][0],
            end_s=tail[-1][0],
            count=len(tail),
            mode=mode,
            q=np.median([v[1] for v in tail], axis=0).tolist(),
            current=med.tolist(),
            current_span=span.tolist(),
            speed_p95=speed.tolist(),
        )
