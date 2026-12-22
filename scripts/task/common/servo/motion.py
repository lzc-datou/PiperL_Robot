"""Causal base-frame motion of a metric centre and its standoff vector.

No marker dimensions, scene clock, trajectory type, RGB or depth data enter
the estimator. Distances are metres. Both vectors share exposure timestamps.
"""
from collections import deque
from dataclasses import replace

import numpy as np

from .geometry import cross3


def bounded(value, maximum):
    return value*min(1., maximum/max(1e-12, np.linalg.norm(value)))


def departure(t, work, *, fast=False):
    """Blend a start from rest only after two coherent displacements.

    Fit work = rest + a * max(0, t + duration)^2 / 2. The time of departure
    is unknown. Marginalise over recent possible onsets instead of using a
    trigger time or extrapolating the derivative of the first noisy frame.
    """
    if len(t) < 12 or t[0] > -.35:
        return None
    rest = work[:-6].mean(0)
    delta = work[-1]-rest
    length = np.linalg.norm(delta)
    if not .00008 < length < (.008 if fast else .0025) or np.max(np.linalg.norm(work[:-6]-rest, axis=1)) > .00016:
        return None
    direction = delta/length
    aligned = direction @ (work[-2]-rest)
    if aligned < .000045:
        return None
    trend = direction @ (work[-1]-work[-3])
    strength = np.clip((length+min(length, aligned)-.00014)/.00013, 0., 1.)*np.clip(
        (trend-.000055)/.00009, 0., 1.)
    if not strength:
        return None
    durations = np.arange(.05, .251, .01)
    x = .5*np.maximum(t+durations[:, None], 0.)**2
    x -= x.mean(1, keepdims=True)
    p = work-work.mean(0)
    # 55 µm observation scatter. Allow faster departures in the MoveJ simulation.
    den = np.sum(x*x, axis=1)+(.000055/(.34 if fast else .063))**2
    rhs = x @ p
    accel = rhs/den[:, None]
    cost = (np.sum(p*p)-np.sum(rhs*accel, axis=1))/.000055**2
    if cost.min() > 6.*len(t):
        return None
    weight = np.exp(-.5*(cost-cost.min()))/den
    weight /= weight.sum()
    strength *= np.clip((.21-weight @ durations)/.07, 0., 1.)
    return (weight*durations) @ accel, bounded(weight @ accel, .50 if fast else .08), strength


class MetricMotion:
    def __init__(self, distance):
        self.distance = distance
        self.fast_preview = self.axis_limits = False
        self.samples = deque(maxlen=20)
        self.band = None
        self.set_speed_scale(.5)
        self.reset()

    def set_speed_scale(self, speed_scale):
        """Regularise derivatives more at low operator speed, without scaling motion."""
        if not np.isfinite(speed_scale) or not .1 <= speed_scale <= 1.:
            raise ValueError('速度倍率须为 0.1 到 1')
        band = min(1., 2.*speed_scale)
        if band == self.band:
            return
        self.band = band
        # Same per-axis observation scatter (80 µm). Narrow the curvature
        # prior at low speed where even one noisy acceleration can consume
        # the whole slew budget. The fitted intercept remains unpenalised.
        self.curvature = band**1.5
        self.penalty = np.diag(np.square([0., .000080/(.08*np.sqrt(band)),
                                          .000080/(.09*self.curvature), .000080/(.60*self.curvature)]))

    def reset(self):
        self.samples.clear()
        self.rates = None
        self.jerk = None
        self.bend = None
        self.anchor = None
        self.still = False

    def update(self, stamp, goal):
        if goal.normal is None or not np.isfinite(stamp) or stamp <= 0.:
            self.reset()
            raise ValueError('位姿跟踪缺少法向或曝光时间')
        if self.samples and not 0. < stamp-self.samples[-1][0] <= .10:
            self.reset()
        value = np.concatenate((goal.center, self.distance*goal.normal))
        self.samples.append((stamp, value))
        while stamp-self.samples[0][0] > .60:
            self.samples.popleft()
        times, values = zip(*self.samples)
        t = np.asarray(times)-stamp
        z = np.asarray(values)
        # Fit in equal length units. Regularising higher derivatives prevents
        # two jittery observations from defining an unbounded extrapolation.
        x = np.column_stack((np.ones(len(t)), t, .5*t**2, t**3/6))
        penalty = self.penalty
        if self.fast_preview:
            # Fit just the recent bend. A longer cubic window biases the derivative
            # when the direction changes rapidly. Regularise jerk in SI units.
            weighted = x.T*np.exp(16.*t)
            penalty = np.diag(np.square([0., .00005/.18, .00005/.42, .00005/2.8]))
        else:
            weighted = x.T*np.exp(12.*t)
        p, v, a, jerk = np.linalg.solve(weighted @ x + penalty, weighted @ (z-value))
        p += value
        if len(t) < 3:
            v[:] = 0.
            a[:] = 0.
        # Bound the influence of an old trajectory after a sudden change.
        if np.linalg.norm(p-value) > .0006 and len(t) >= 5:
            self.reset()
            self.samples.append((stamp, value))
            p, v, a = value.copy(), np.zeros(6), np.zeros(6)
        # Coalesce repeated sub-pixel jitter, while watching both translation
        # and tilt for departure. Never reuse a target on a missing exposure.
        start = departure(t, z[:, :3]-z[:, 3:], fast=self.fast_preview) if len(self.samples) >= 12 else None
        if start is not None and start[2] > .15:
            self.anchor = None
        elif self.anchor is not None:
            delta = value-self.anchor
            if np.linalg.norm(delta) > .00012 or np.linalg.norm(delta[:3]-delta[3:]) > .00008:
                self.anchor = None
        elif len(self.samples) >= 5:
            recent = z[-6:]
            mean = recent.mean(0)
            if np.max(np.linalg.norm(recent-mean, axis=1)) < .00009:
                self.anchor = mean
        self.still = self.anchor is not None
        if self.still:
            p, v, a = self.anchor.copy(), np.zeros(6), np.zeros(6)
        n = p[3:]/np.linalg.norm(p[3:])
        # Derivatives of a unit normal have a tangent velocity and a radial
        # acceleration. Include the latter in the standoff acceleration.
        dn = (v[3:]-n*(v[3:] @ n))/self.distance
        ddn = (a[3:]-n*(a[3:] @ n))/self.distance-n*(dn @ dn)
        velocity = v[:3]-self.distance*dn
        acceleration = a[:3]-self.distance*ddn
        self.jerk = None
        if self.still:
            self.bend = None
        if not self.still and len(self.samples) >= 8:
            # Only forecast a change of slope once the cubic term is observable.
            # This is target motion, independent of the Guard's joint jerk limit.
            self.jerk = bounded(jerk[:3]-jerk[3:], 3. if self.fast_preview else .35)
            if start is not None:
                speed, slope, weight = start
                weight *= self.curvature
                velocity += weight*(speed-velocity)
                acceleration += weight*(slope-acceleration)
                self.jerk *= 1.-weight
            # The weighted fit underestimates the newest curvature when
            # approaching a turn. Advance only a coherent decrease of
            # speed, along the measured tangent. No lateral correction.
            speed = np.linalg.norm(velocity)
            if not self.fast_preview and self.bend is not None and speed > .01 and self.bend @ self.jerk > 0.:
                fall = -(self.bend @ velocity)
                if fall > 0.:
                    confidence = min(1., fall/.005)*min(1., (speed-.01)/.015)
                    acceleration -= min(.016, .09*fall/speed)*confidence*velocity/speed
            if self.bend is None:
                self.bend = self.jerk.copy()
            else:
                self.bend += -np.expm1(t[-2]/.048)*(self.jerk-self.bend)
        self.rates = (velocity, acceleration, cross3(n, dn), cross3(n, ddn))
        pose = goal.pose.copy()
        pose[:3] = p[:3]-self.distance*n
        return replace(goal, center=p[:3], normal=n, pose=pose)

    def feedforward(self, cfg):
        v, a, omega, alpha = self.rates
        gain = cfg['feedforward_gain']
        if self.axis_limits:
            return gain*v, gain*a, np.array([omega, alpha])
        return (gain*bounded(v, cfg['feedforward_max_mps']),
                gain*bounded(a, .55 if self.fast_preview else .18),
                np.array([bounded(omega, np.deg2rad(cfg['normal_goal_rate_deg_s'])),
                          bounded(alpha, 1.13 if self.fast_preview else .50)]))


class MotionPreview:
    """Causal local regression of centre and standoff, both in base-frame metres."""

    @classmethod
    def fit(cls, samples, distance):
        # A short history or a stationary board makes the extrapolated
        # derivative noise-dominated. Keep the ordinary estimator in that case.
        if len(samples) < 8 or samples[-1][0]-samples[0][0] < .20:
            return None
        recent = np.array([value for stamp, value in samples if samples[-1][0]-stamp <= .20])
        if np.max(np.linalg.norm(recent-recent[-1], axis=1)) < .00045:
            return None
        return cls(samples, distance)

    def __init__(self, samples, distance):
        stamps, values = zip(*samples)
        self.t = np.asarray(stamps)-stamps[-1]
        self.distance = distance
        self.origin = values[-1].copy()
        # Regularised squared-exponential kernel. Centre the data at the
        # observation, so translating the arm cannot alter the forecast.
        self.width = .50
        k = self.kernel(self.t[:, None]-self.t)
        self.weights = np.linalg.solve(k + .001**2*np.eye(len(k)), values-self.origin)

    def kernel(self, dt):
        return np.exp(-.5*(dt/self.width)**2)

    def at(self, horizon):
        dt = self.t-horizon
        k = self.kernel(dt)
        p = self.origin+k @ self.weights
        v = (k*dt/self.width**2) @ self.weights
        length = np.linalg.norm(p[3:])
        if not .9*self.distance < length < 1.1*self.distance:
            return None
        n = p[3:]/length
        omega = np.cross(n, v[3:])/length
        return p[:3]-self.distance*n, n, v[:3]-self.distance*np.cross(omega, n), omega
