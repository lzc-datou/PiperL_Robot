"""Causal, multi-rate position and normal observations in base_link."""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.common.servo.geometry import cross3
from scripts.task.common.servo.motion import bounded
from scripts.task.common.servo.target import TrackingTarget


class FrameMotion:
    """Fit once per exposure. Forecasting never appends a synthetic observation."""

    def __init__(self, visual, period, method='polynomial', *, noisy=False, forecast_s=None):
        if method not in ('hold', 'linear', 'polynomial') or not 0. < period <= .1:
            raise ValueError('无效观测周期或预测方法')
        self.method = method
        self.period = period
        self.max_gap = min(1.5*period, visual['max_age_s'])
        self.validity = self.max_gap if forecast_s is None else forecast_s
        if not 0. < self.validity <= visual['max_age_s']:
            raise ValueError('帧预测时域超过观测有效期')
        self.cfg = visual
        limits = visual.get('prediction', {})
        self.center_speed = limits.get('center_speed_mps', visual['linear_speed_mps'])
        self.tilt_speed = np.deg2rad(limits.get('tilt_speed_deg_s', visual['angular_speed_deg_s']))
        self.distance = visual['distance_m']
        self.smooth = noisy and method == 'polynomial'
        self.history = deque(maxlen=12 if self.smooth else 4)
        self.tilt_peak = 0.
        self.revision = 0
        self.goal = None

    def clear(self):
        self.history.clear()
        self.tilt_peak = 0.
        self.goal = None

    def _observe(self, goal, stamp, now):
        if not np.isfinite([stamp, now]).all() or not 0. <= now-stamp <= self.validity:
            raise ValueError('观测过期或时间超前')
        if goal.normal is None or goal.corners is None or goal.viewing_cos is None or goal.viewing_cos < .1:
            raise ValueError('法向或角点不可用')
        for value, shape in ((goal.center, (3,)), (goal.normal, (3,)), (goal.corners, (4, 3)),
                             (goal.pose, (7,)), (goal.viewing_cos, ())):
            if np.shape(value) != shape or not np.isfinite(value).all():
                raise ValueError('观测维度或数值异常')
        if abs(np.linalg.norm(goal.normal)-1.) > 1.e-5 or abs(np.linalg.norm(goal.pose[3:])-1.) > 1.e-5:
            raise ValueError('观测方向未归一化')
        if self.history:
            dt = stamp-self.history[-1][0]
            if dt <= 0.:
                raise ValueError('曝光重复或倒退')
            if dt > self.max_gap:
                raise ValueError('帧间隔过长，需重新审批')
            if dt < .5*self.period:
                raise ValueError('曝光时间间隔异常')
            cfg = self.cfg
            angle = np.arccos(np.clip(goal.normal @ self.goal.normal, -1., 1.))
            if (np.linalg.norm(goal.center-self.goal.center) > cfg['stationary_position_m']+dt*self.center_speed
                    or angle > np.deg2rad(cfg['stationary_angle_deg']+dt*cfg['normal_goal_rate_deg_s'])):
                raise ValueError('视觉中心或法向跳变')
        self.goal = goal
        self.revision += 1
        self.history.append((stamp, np.concatenate((goal.center, self.distance*goal.normal))))

    def accept(self, goal, stamp, now):
        self._observe(goal, stamp, now)
        # Time in frame periods keeps the small Vandermonde system well conditioned.
        ts, values = zip(*self.history)
        values = np.asarray(values)
        u = (np.asarray(ts)-stamp)/self.period
        degree = min(len(ts)-1, {'hold': 0, 'linear': 1, 'polynomial': 3}[self.method])
        self.coef = np.zeros((4, 6))
        if self.smooth and degree == 3 and now-stamp > self.period:
            # Once transport alone exceeds a frame, extrapolating cubic PnP
            # noise for another 2–3 periods is unstable. Penalize curvature in
            # frame units and damp the cubic term across a longer window.
            x = np.vander(u, 4, increasing=True)
            weighted = x.T*np.exp(.43*u)
            system = weighted @ x + np.diag([0., .001, .04, 3.])
            self.coef[:] = np.linalg.solve(system, weighted @ (values-values[-1]))
            # Third differences reject constant acceleration. In noisy data
            # shrink the fit towards the recent linear trend, not a stale pose.
            scatter = np.linalg.norm(np.diff(values, n=3, axis=0), axis=1)/np.sqrt(20.)
            noise = np.clip((np.median(scatter)-.00006)/.00020, 0., 1.)
            if noise:
                short = x[-5:, :2]
                linear = np.linalg.lstsq(short, values[-5:]-values[-1], rcond=None)[0]
                self.coef *= 1.-noise
                self.coef[:2] += noise*linear
        elif self.smooth and degree == 3:
            # Downweight older images and penalize cubic curvature changes.
            # Normal/center errors enter in metres, time in frame periods.
            def fit(length, decay, penalty):
                x = np.vander(u[-length:], 4, increasing=True)
                weighted = x.T*np.exp(decay*u[-length:])
                system = weighted @ x + np.diag([0., 0., 0., penalty])
                return np.linalg.solve(system, weighted @ (values[-length:]-values[-1]))

            self.coef[:] = fit(6, 1.5, .01)
            if len(ts) < 12:
                # With almost no translational or tilt signal, derivatives of
                # the image noise dominate. Do not amplify them at startup.
                if (np.max(np.linalg.norm(values[:, :3]-values[0, :3], axis=1)) < .0005
                        and np.max(np.linalg.norm(values[:, 3:]-values[0, 3:], axis=1)) < .0002):
                    self.coef[1:, 3:] = 0.
                    self.coef[0, 3:] = np.mean(values[:, 3:]-values[-1, 3:], axis=0)
            else:
                # Slow tilt makes subpixel PnP jitter dominate the derivative.
                # Blend in a longer fit only while measured tilt rates are low.
                dn = np.diff(values[:, 3:], axis=0)/np.diff(ts)[:, None]
                rms = np.sqrt(np.mean(np.sum(dn*dn, axis=1)))/self.distance
                blend = np.clip((.36-rms)/.18, 0., 1.)
                if blend:
                    self.coef[:, 3:] += blend*(fit(12, .22, .1)[:, 3:]-self.coef[:, 3:])
                # Retain a mid-band window through reversals. Slowly release
                # its peak detector so one slow frame cannot change windows.
                self.tilt_peak = max(rms, self.tilt_peak*.997)
                burst = np.linalg.norm(dn, axis=1).max()/self.distance
                if burst > .55:
                    self.tilt_peak = max(self.tilt_peak, burst)
                mid = min(1., (self.tilt_peak-.18)/.10, (.52-self.tilt_peak)/.05)
                if mid > 0.:
                    self.coef[:, 3:] += mid*(fit(9, .2, .02)[:, 3:]-self.coef[:, 3:])
        elif degree:
            x = np.vander(u[-degree-1:], degree+1, increasing=True)
            self.coef[:degree+1] = np.linalg.solve(x, values[-degree-1:]-values[-1])
        if degree == 1 and self.method == 'polynomial':
            # With just one displacement use a bounded departure from rest.
            # Discard this prior as soon as two displacements are observable.
            dv = self.coef[1]
            limit = .5*.6*self.period**2
            boost = dv*min(1., limit/max(np.linalg.norm(dv), 1e-12))
            self.coef[1] = dv+boost
            self.coef[2] = boost
        self.coef[0] += values[-1]

    def predict(self, now):
        if not self.history:
            raise ValueError('尚无有效观测')
        stamp = self.history[-1][0]
        expiry = stamp+self.validity
        if not stamp <= now <= expiry:
            raise ValueError('帧间预测过期或时间超前')
        u = (now-stamp)/self.period
        c = self.coef
        value = c[0]+u*(c[1]+u*(c[2]+u*c[3]))
        speed = (c[1]+u*(2*c[2]+u*3*c[3]))/self.period
        slope = (2*c[2]+u*6*c[3])/self.period**2
        length = np.linalg.norm(value[3:])
        if not .9*self.distance < length < 1.1*self.distance:
            raise ValueError('法向预测异常')
        n = value[3:]/length
        radial = n @ speed[3:]
        dn = (speed[3:]-n*radial)/length
        ddn = (slope[3:]-n*(n @ slope[3:])-2*radial*dn)/length - n*(dn @ dn)
        v = speed[:3]-self.distance*dn
        a = slope[:3]-self.distance*ddn
        omega = cross3(n, dn)
        if np.linalg.norm(speed[:3]) > self.center_speed or np.linalg.norm(omega) > self.tilt_speed:
            raise ValueError('预测变化速度异常')
        # Transport the observed transverse axes by the shortest swing. Do not
        # command board roll or use current scene truth for visibility constraints.
        q = np.empty(4)
        q[:3] = cross3(self.goal.normal, n)
        q[3] = 1.+self.goal.normal @ n
        swing = Rotation.from_quat(q)
        pose = self.goal.pose.copy()
        pose[:3] = value[:3]-self.distance*n
        pose[3:] = (swing*Rotation.from_quat(pose[3:])).as_quat()
        corners = swing.apply(self.goal.corners-self.goal.center)+value[:3]
        target = TrackingTarget(pose, now, 'camera', self.revision, expiry, True, v, a,
                                (omega, cross3(n, ddn)), observed_at=stamp)
        return target, corners

    def view_forecast(self, target, corners, horizon):
        """Constant spatial velocity over the visibility check, independent of TCP motion."""
        if len(self.history) < 3:
            return None
        n = target.normal
        center = target.position+self.distance*n
        omega = target.angular[0]
        velocity = target.velocity+self.distance*cross3(omega, n)
        return tuple(Rotation.from_rotvec(omega*dt).apply(corners-center)+center+dt*velocity
                     for dt in (.5*horizon, horizon))


class ApprovedFrames:
    """Bind each camera fit to a full MoveIt approval, never to an IK waypoint."""

    def __init__(self, visual):
        options = visual['prediction']
        self.fit = FrameMotion(visual, 1./options['camera_hz'], noisy=options['smooth_rgb'],
                               forecast_s=options['horizon_s'])
        self.pending = deque(maxlen=16)
        self.reset()

    def reset(self):
        self.pending.clear()
        self.fit.clear()
        self.key = None
        self.status = 'reset'

    def remember(self, revision, stamp, goal):
        # Re-approval of an identical pose may reuse a revision but not a stamp.
        self.pending.append(((revision, stamp), goal))

    def forecast(self, approved, stamp, now, scale, boundary):
        """Fit in camera time, project by the conservatively mapped monotonic age."""
        age = now-approved.stamp
        expiry = min(approved.valid_until, approved.stamp+self.fit.validity)
        if not approved.moving or stamp is None or not approved.stamp <= now <= expiry:
            self.status = 'expired'
            return None
        key = approved.revision, stamp
        if key != self.key:
            goal = next((g for k, g in reversed(self.pending) if k == key), None)
            if goal is None or not np.allclose(approved.pose, goal.pose, atol=1e-9, rtol=0.):
                self.status = 'unmatched'
                return None
            if self.key is not None:
                if key[0] < self.key[0] or stamp <= self.key[1]:
                    self.status = 'out_of_order'
                    return None
                if stamp-self.key[1] > self.fit.max_gap:
                    self.fit.clear()
            try:
                self.fit.accept(goal, stamp, stamp+age)
            except (ValueError, np.linalg.LinAlgError):
                self.fit.clear()
                self.status = 'rejected'
                return None
            self.key = key
        # A cubic requires four independent observations. Never use a partial
        # startup derivative on hardware or hold a previous forecast on failure.
        if len(self.fit.history) < 4:
            self.status = 'warming'
            return None
        try:
            predicted, _ = self.fit.predict(stamp+age)
        except ValueError:
            self.status = 'invalid'
            return None
        cfg = self.fit.cfg
        speed = min(cfg['feedforward_max_mps'], scale*cfg['linear_speed_mps'])
        spin = np.deg2rad(min(cfg['normal_goal_rate_deg_s'], scale*cfg['angular_speed_deg_s']))
        # Preserve the original transport budgets even if a cubic fit overshoots.
        delta = predicted.position-approved.position
        swing = (Rotation.from_quat(predicted.pose[3:])*Rotation.from_quat(approved.pose[3:]).inv()).as_rotvec()
        fraction = min(1., speed*age/max(np.linalg.norm(delta), 1e-12),
                       spin*age/max(np.linalg.norm(swing), 1e-12))
        pose = approved.pose.copy()
        pose[:3] += fraction*delta
        pose[3:] = (Rotation.from_rotvec(fraction*swing)*Rotation.from_quat(pose[3:])).as_quat()
        if boundary(pose):
            self.status = 'boundary'
            return None
        self.status = 'predicted'
        omega, alpha = predicted.angular
        return TrackingTarget(pose, now, 'camera', approved.revision, expiry, True,
                              bounded(predicted.velocity, speed), predicted.acceleration,
                              (bounded(omega, spin), alpha),
                              observed_at=approved.stamp)
