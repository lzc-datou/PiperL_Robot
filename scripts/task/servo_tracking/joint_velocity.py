"""Continuous-time joint velocity shaping for irregularly sampled references."""
from collections import deque

import numpy as np

from .core import vector


class JointVelocityFilter:
    """Average a slew-limited velocity over 2*A/J seconds.

    For input u with |du/dt| <= A, the average has acceleration
    (u(t)-u(t-W))/W and jerk bounded by 2*A/W. Linear segments make the
    integral exact at each tick. The prehistory is stationary.
    """
    def __init__(self, acceleration, jerk):
        if not all(np.isfinite(x) and x > 0 for x in (acceleration, jerk)):
            raise ValueError('加速度和 jerk 上限必须为正')
        self.acceleration = acceleration
        self.window = 2*acceleration/jerk
        self.samples = deque()

    def reset(self):
        self.samples.clear()

    def update(self, now, target, timeout):
        target = vector(target, 6)
        if not np.isfinite(now):
            raise ValueError('速度命令时钟无效')
        if not self.samples:
            self.samples.extend([(now-self.window, np.zeros(6)), (now, np.zeros(6))])
            return np.zeros(6)
        t0, old = self.samples[-1]
        dt = now-t0
        if not 0 < dt <= timeout:
            raise ValueError('速度命令间隔超时或逆序')
        limit = self.acceleration*dt
        self.samples.append((now, old+np.clip(target-old, -limit, limit)))
        start = now-self.window
        while len(self.samples) > 1 and self.samples[1][0] <= start:
            self.samples.popleft()
        integral = np.zeros(6)
        t0, v0 = self.samples[0]
        for t1, v1 in list(self.samples)[1:]:
            left = max(start, t0)
            vleft = v1+(v0-v1)*((t1-left)/(t1-t0))
            integral += (t1-left)*.5*(vleft+v1)
            t0, v0 = t1, v1
        return integral/self.window


MIT_EXPIRY_S = .10


def brake_duration(peak_speed, acceleration, jerk):
    return max(1.5*peak_speed/acceleration, np.sqrt(6*peak_speed/jerk))


def coordinated_bounds(low, high, previous, caps, acceleration, jerk, period):
    """Reserve the filter window, two ticks and Guard's common cubic stop."""
    lag = 2.*acceleration/jerk + 2.*period
    peak = np.max(abs(previous)) + acceleration*lag
    # Another axis can still accelerate while this one brakes. At speed
    # v <= peak, the extra travel plus increase in predicted stopping
    # distance is <= v*t - 1.25*A*t² <= .2*v*peak/A (cubic A branch).
    horizon = MIT_EXPIRY_S + lag + .5*brake_duration(peak, acceleration, jerk) + .2*peak/acceleration
    return (-np.minimum(caps, np.maximum(low, 0.)/horizon),
            np.minimum(caps, np.maximum(high, 0.)/horizon))


class MitBrake:
    """Cubic velocity ramp to rest, with an analytic matching position reference."""
    def __init__(self, position, velocity, acceleration, jerk):
        self.origin = vector(position, 6).copy()
        self.velocity = vector(velocity, 6).copy()
        speed = np.max(abs(self.velocity))
        self.duration = brake_duration(speed, acceleration, jerk)

    def sample(self, elapsed):
        u = np.clip(elapsed/self.duration, 0., 1.) if self.duration else 1.
        q = self.origin + self.duration*self.velocity*(u - u**3 + .5*u**4)
        return q, self.velocity*(1. - 3*u*u + 2*u**3)
