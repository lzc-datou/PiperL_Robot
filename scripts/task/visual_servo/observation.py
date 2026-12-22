"""Match a camera exposure to a bracket of measured TCP feedback."""
from collections import deque
import math

import numpy as np

from scripts.tools.handeye_calibration.quality import interpolate_transform
from .geometry import CameraTarget, chessboard_target, matrix, uses_joint_qp


def position_feedforward(estimate, error, band):
    # A receding target still needs velocity feedforward at large tracking error.
    # Fade opposing feedforward on a reversal while position feedback catches up.
    if np.dot(estimate, error) >= 0.:
        return estimate
    return estimate*max(0., 1.-np.linalg.norm(error)/band)


class CenterVelocity:
    """Estimate base-frame board translation from consecutive exposures."""
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self.stamp, self.center = 0., None
        self.velocity = np.zeros(3)

    def update(self, stamp, center):
        dt = stamp-self.stamp
        if self.center is not None and dt <= 0.:
            return np.zeros(3)
        maximum = self.config['feedforward_max_mps']
        if self.center is None or dt > self.config['max_age_s']:
            self.velocity[:] = 0.
        else:
            raw_velocity = (center-self.center)/dt
            speed = np.linalg.norm(raw_velocity)
            if speed > maximum*2.5 or speed < self.config['feedforward_deadband_mps']:
                self.velocity[:] = 0.
            else:
                if raw_velocity @ self.velocity < 0.:
                    self.velocity[:] = 0.
                weight = -math.expm1(-dt/self.config['feedforward_filter_s'])
                self.velocity += weight*(raw_velocity*min(1., maximum/max(speed, 1e-12))-self.velocity)
        self.stamp, self.center = stamp, center.copy()
        # The norm threshold avoids commanding motion from fixed-board depth noise.
        if np.linalg.norm(self.velocity) < self.config['feedforward_deadband_mps']:
            return np.zeros(3)
        return self.velocity*self.config['feedforward_gain']


class AlphaBetaCenter:
    """Constant-velocity estimate in base_link, driven by distinct exposures."""
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self.center = self.stamp = None
        self.velocity = np.zeros(3)
        self.window = deque(maxlen=32)

    def update(self, stamp, center):
        dt = stamp-self.stamp if self.stamp is not None else 0.
        if self.stamp is not None and dt <= 0:
            return np.zeros(3)
        if self.center is None or dt > self.config['max_age_s']:
            self.reset()
            self.center = center.copy()
        else:
            predicted = self.center + dt*self.velocity
            innovation = center-predicted
            pole = math.exp(-dt/self.config['feedforward_filter_s'])
            self.center = predicted + (1.-pole*pole)*innovation
            self.velocity += (1.-pole)**2/dt*innovation
        self.stamp = stamp
        self.window.append((stamp, center.copy()))
        while len(self.window)>1 and stamp-self.window[0][0] > .30:
            self.window.popleft()
        limit = self.config['feedforward_max_mps']
        self.velocity *= min(1., limit/max(np.linalg.norm(self.velocity), 1e-12))
        if len(self.window)<3 or np.linalg.norm(self.center-self.window[0][1]) <= self.config['stationary_position_m']:
            self.velocity[:] = 0.
        return self.velocity*self.config['feedforward_gain']


class WorkpointMotion:
    """Fit continuous base-frame TCP goals before IK or stationary coalescing."""

    def __init__(self, config, adaptive=False):
        self.config = config
        self.adaptive = adaptive
        self.history = deque(maxlen=96)
        self.normals = deque(maxlen=24)
        self.samples = deque(maxlen=24)
        self.reset()

    def reset(self):
        self.samples.clear()
        self.trim_s = 0.
        self.onset = None
        self.history.clear()
        self.oscillation_hz = None
        self.normals.clear()
        self.rotation_motion = None
        self.short_weight = 0.
        self.acceleration = np.zeros(3)
        self.moving = False

    def align(self, error, velocity):
        """Trim extrapolation from the along-track residual at the same exposure."""
        speed = np.linalg.norm(velocity)
        if (not self.moving or speed < .012 or np.linalg.norm(error) > .003
                or len(self.samples) < 2):
            self.trim_s = 0.
            return 0.
        dt = self.samples[-1][0]-self.samples[-2][0]
        lag = (error @ velocity)/speed**2
        # Bound both time and spatial correction, even at high board speeds.
        bound = min(.015, .0005/speed)
        weight = -np.expm1(-dt/.12)
        self.trim_s = float(np.clip(self.trim_s+weight*(np.clip(lag, -bound, bound)-self.trim_s),
                                    -bound, bound))
        return self.trim_s

    def _oscillation(self):
        """Fit a repeating turn only after validating on held-out recent frames."""
        if len(self.history) < 22:
            return None
        times, points = zip(*self.history)
        t = np.array(times)-times[-1]
        if -t[0] < .85 or np.diff(t).max() > .10:
            return None
        positions = np.array(points)
        travel = np.linalg.norm(np.ptp(positions, axis=0))
        if travel < .008:
            return None
        # Unknown frequency, offset and direction. The last three frames
        # must agree before a periodic extrapolation replaces local motion.
        best = None
        for omega in np.linspace(1.2, 5.4, 22):
            if -omega*t[0] < 3.:
                continue
            design = np.column_stack((np.ones_like(t), np.sin(omega*t), np.cos(omega*t)))
            coeff = np.linalg.lstsq(design[:-3], positions[:-3], rcond=None)[0]
            error = np.linalg.norm(design @ coeff-positions, axis=1)
            score = np.sqrt(np.mean(error**2))
            if best is None or score < best[0]:
                best = score, omega, design, error
        if best is None:
            return None
        score, omega, design, error = best
        tolerance = min(.0012, .03*travel)
        if score > tolerance or error[-3:].max() > 2.*tolerance:
            return None
        offset, sine, cosine = np.linalg.lstsq(design, positions, rcond=None)[0]
        self.oscillation_hz = float(omega/(2.*np.pi))
        return offset+cosine, omega*sine, -omega**2*cosine

    def _adaptive_fit(self, t, values, baseline):
        # Downweight short fits when depth scatter dominates the recent bend.
        mask = t >= -.26
        recent = t[mask]
        if len(recent) < 5 or -recent[0] < .14:
            return baseline
        design = np.column_stack((np.ones_like(recent), recent, .5*recent**2))
        fit = np.linalg.lstsq(design, values[mask], rcond=None)[0]
        residual = np.linalg.norm(values[mask]-design @ fit, axis=1)
        noise = max(.00008, np.median(residual))
        bend = np.linalg.norm(fit[2]) * recent[0]**2
        weight = np.clip((bend/noise-8.)/30., 0., 1.)
        weight *= np.clip(2.-residual.max()/(4.*noise), 0., 1.)
        self.short_weight = float(weight)
        # At a reversal, the long-window cubic can overshoot acceleration.
        # Blend the two derivatives, retaining cubic accuracy at low curvature.
        result = baseline.copy()
        result[:3] += weight*(fit-result[:3])
        # A short quadratic lags changes of curvature. Extrapolate jerk
        # only if a longer history resolves it above the depth noise.
        if len(t) >= 9 and -t[0] >= .30:
            cubic = np.column_stack((np.ones_like(t), t, .5*t*t, t**3/6.))
            smooth = np.linalg.lstsq(cubic, values, rcond=None)[0]
            scatter = np.linalg.norm(values-cubic @ smooth, axis=1)
            trust = np.clip(1.-scatter.max()/.00025, 0., 1.)
            result += trust*(smooth-result)
        return result

    def _normal_rates(self, stamp, normal):
        if normal is None:
            self.normals.clear()
            return
        self.normals.append((stamp, normal.copy()))
        while stamp-self.normals[0][0] > .32:
            self.normals.popleft()
        if len(self.normals) < 5:
            return
        times, axes = zip(*self.normals)
        t = np.array(times)-stamp
        gap = np.diff(t).max() > .1
        if -t[0] < .14 or (gap and not uses_joint_qp(self.config)):
            return
        design = np.column_stack((np.ones_like(t), t, .5*t*t))
        coeff = np.linalg.lstsq(design, axes, rcond=None)[0]
        residuals = np.linalg.norm(design @ coeff-axes, axis=1)
        if gap and (residuals.max() > .001 or np.linalg.norm(coeff[1]) > np.deg2rad(35.)):
            # Old pre-gap samples may belong to the stationary phase. Recover
            # only from an independently supported, coherent fresh segment.
            if -t[-4] < .09 or np.diff(t[-4:]).max() > .10:
                return
            t, design, axes = t[-4:], design[-4:], axes[-4:]
            coeff = np.linalg.lstsq(design, axes, rcond=None)[0]
            residuals = np.linalg.norm(design @ coeff-axes, axis=1)
            if (residuals.max() > .00035 or np.linalg.norm(coeff[1]) > np.deg2rad(35.)
                    or np.linalg.norm(coeff[2]) > np.deg2rad(self.config['angular_acceleration_deg_s2'])):
                return
        noise = np.median(residuals)
        travel = np.linalg.norm(np.ptp(axes, axis=0))
        floor = .002
        if uses_joint_qp(self.config):
            floor = .0001
            if len(t) >= 6:
                # Use a shorter horizon only when the observed plane is stable.
                local = np.linalg.lstsq(design[-6:], axes[-6:], rcond=None)[0]
                residual = np.linalg.norm(design[-6:] @ local-axes[-6:], axis=1)
                if residual.max() < .00035:
                    coeff, noise = local, float(residual.max())
            if len(t) >= 8 and -t[0] >= .25:
                # Resolve the change of angular acceleration on a smooth
                # arc without importing a known frequency or phase.
                cubic = np.column_stack((design, t**3/6.))
                fit = np.linalg.lstsq(cubic, axes, rcond=None)[0]
                residual = np.linalg.norm(cubic @ fit-axes, axis=1).max()
                weight = np.clip(1.-residual/.00025, 0., 1.)
                if np.linalg.norm(fit[3]) < 3.:
                    coeff += weight*(fit[:3]-coeff)
        confidence = np.clip(1.-max(4.*noise, floor)/max(travel, 1e-9), 0., 1.)
        omega = np.cross(normal, coeff[1])*confidence
        alpha = np.cross(normal, coeff[2])*confidence
        cap = np.deg2rad(self.config['normal_goal_rate_deg_s'])
        omega *= min(1., cap/max(np.linalg.norm(omega), 1e-10))
        self.rotation_motion = np.array([omega, alpha])

    def _tilt_rates(self, normal_history):
        """Recover the derivative of a fast turn from paired depth measurements.

        A rate-limited normal has constant slope until it catches up, even
        when the board is already braking. Keep the position/IK reference
        unchanged. Only trust a short coherent arc on matching exposures.
        """
        if normal_history is None or min(len(normal_history), len(self.normals), len(self.samples)) < 5:
            return None
        ts, raw = zip(*list(normal_history)[-5:])
        if np.linalg.norm(raw[-1]-self.normals[-1][1]) < .002 and np.linalg.norm(
                raw[0]-self.normals[-5][1]) < .002:
            return None
        tn, axes = zip(*list(self.normals)[-5:])
        tp, points = zip(*list(self.samples)[-5:])
        if ts != tn or ts != tp:
            return None
        t = np.asarray(ts)-ts[-1]
        if not .10 <= -t[0] <= .18 or np.max(np.diff(t)) > .055:
            return None
        true_axes = np.asarray(raw)
        measured = points + self.config['distance_m']*(np.asarray(axes)-true_axes)
        design = np.column_stack([np.ones(5), t, .5*t*t])
        values = np.column_stack([measured, true_axes])
        fit = np.linalg.lstsq(design, values, rcond=None)[0]
        residuals = design @ fit-values
        if (np.linalg.norm(residuals[:, :3], axis=1).max() > .00013
                or np.linalg.norm(residuals[:, 3:], axis=1).max() > .00045
                or np.linalg.norm(fit[1, 3:]) > np.deg2rad(60.)
                or np.linalg.norm(fit[2, 3:]) > np.deg2rad(180.)):
            return None
        return fit[1:, :3]

    @staticmethod
    def _departure(t, points, normals=None):
        """Estimate a slow start from two aligned departures from a quiet baseline.

        For locally constant acceleration from rest, sqrt(distance) grows
        linearly with time. No known ramp time or oscillator phase is used.
        Reject a single spike, scatter, discontinuities and ill-spaced images.
        """
        if len(t) < 6 or not .015 <= -t[-2] <= .065:
            return None
        rest = points[-6:-2]
        origin = rest.mean(axis=0)
        noise = np.linalg.norm(rest-origin, axis=1).max()
        first, last = points[-2:]-origin
        d1, d2 = np.linalg.norm(first), np.linalg.norm(last)
        if not (max(4.*noise, 1e-6) < d1 < .6*d2 and .00004 < d2 < .0006):
            return None
        ratio = d1/d2
        if first @ last <= .85*d1*d2:
            # At subpixel travel the first colour centroid can be poorly
            # resolved. Require independent, aligned *depth* changes in both
            # exposures before estimating a common ramp from the normal.
            if normals is None or len(normals) < 6:
                return None
            times, axes = zip(*list(normals)[-6:])
            if not np.allclose(np.asarray(times)-times[-1], t[-6:], atol=1e-6, rtol=0.):
                return None
            quiet = np.asarray(axes[:4])
            a, b = axes[-2:]-quiet.mean(axis=0)
            u, v = np.linalg.norm(a), np.linalg.norm(b)
            if not (max(4.*np.linalg.norm(np.ptp(quiet, axis=0)), 1e-6) < u < .6*v
                    and .0001 < v < .004 and a @ b > .98*u*v):
                return None
            ratio = u/v
        slope = np.sqrt(d2)*(1.-np.sqrt(ratio))/(-t[-2])
        if not 0. < 2.*slope**2 < .18:
            return None
        return (2.*slope/np.sqrt(d2))*last, (2.*slope**2/d2)*last

    def update(self, stamp, measured, filtered, *, normal=None, normal_history=None):
        self.rotation_motion = None
        self.short_weight = 0.
        window = max(.18, self.config['feedforward_filter_s'] * 4.)
        self.acceleration = np.zeros(3)
        if self.samples and stamp <= self.samples[-1][0]:
            return filtered, np.zeros(3)
        if self.samples and stamp-self.samples[-1][0] > self.config['max_age_s']:
            self.reset()
        if self.adaptive and self.samples:
            previous_stamp, previous_point = self.samples[-1]
            # A changed observation branch cannot provide a useful derivative.
            # Keep target validation independent and rebuild the rate history.
            travel = np.linalg.norm(measured-previous_point)
            allowance = 2.*self.config['feedforward_max_mps']*(stamp-previous_stamp)
            if travel > allowance+3.*self.config['stationary_position_m']:
                self.reset()
        while self.samples and stamp-self.samples[0][0] > window:
            self.samples.popleft()
        if self.adaptive:
            self.oscillation_hz = None
            self.history.append((stamp, measured.copy()))
            while stamp-self.history[0][0] > 1.95:
                self.history.popleft()
            self._normal_rates(stamp, normal)
        self.samples.append((stamp, measured.copy()))
        if len(self.samples) < 5 or stamp-self.samples[0][0] < .12:
            self.moving = False
            return filtered, np.zeros(3)
        times, points = zip(*self.samples)
        t = np.asarray(times)-stamp
        span = -t[0]
        points = np.asarray(points)
        # Near rest, require displacement in at least two frames. A single
        # depth outlier at either endpoint has high leverage on a polynomial.
        band = self.config['stationary_position_m']
        center = np.median(points, axis=0)
        distances = np.linalg.norm(points-center, axis=1)
        fast = uses_joint_qp(self.config)
        if fast and not self.moving:
            self.onset = None
            departure = self._departure(t, points, normal_history)
            if departure is not None:
                velocity, accel = departure
                gain = self.config['feedforward_gain']
                if (np.linalg.norm(accel) <= self.config['linear_acceleration_mps2']
                        and np.linalg.norm(velocity) <= self.config['feedforward_max_mps']):
                    self.moving = True
                    self.onset = stamp+t[-3]
                    self.acceleration = gain*accel
                    delta = measured-filtered
                    return filtered+delta*min(1., band/max(np.linalg.norm(delta), 1e-12)), gain*velocity
            recent = points[-4:]
            turn = recent[-1]-recent[0]
            # Two consecutive significant displacements are required. Infer
            # the ramp from measured points, never from the fixture phase.
            if (np.linalg.norm(turn) > .000075 and
                    np.count_nonzero(np.diff(recent, axis=0) @ turn > .000010*np.linalg.norm(turn)) >= 2):
                self.onset = t[-4]+stamp
        if self.onset is not None:
            # Grow the fit with the new motion. Re-introducing the entire
            # stationary history on frame two underestimates acceleration.
            if stamp-self.onset < window:
                count = max(5, int(np.count_nonzero(t >= self.onset-stamp-1e-6)))
                t, points = t[-count:], points[-count:]
                span = -t[0]
            else:
                self.onset = None
        if np.count_nonzero(distances > (.008 if fast else .05)*band) < 2:
            self.moving = False
            return filtered, np.zeros(3)
        # Fit derivatives at the exposure. Regularize curvature and jerk in
        # physical units so short histories converge to a straight line.
        design = np.column_stack([np.ones_like(t), t, .5*t*t, t**3/6.])
        penalty = np.diag([0., 0., .001, .00065] if fast else [0., 0., .0025, .0018])
        coefficients = np.linalg.lstsq(np.vstack((design, penalty)),
                                        np.vstack((points, np.zeros((4, 3)))), rcond=None)[0]
        fitted = design @ coefficients
        noise = np.median(np.linalg.norm(points-fitted, axis=1))
        travel = np.linalg.norm(np.ptp(fitted, axis=0))
        # Hold motion through a reversal when curvature is resolved above noise.
        threshold = max((2.5 if self.moving else 4.)*noise, band*(.05 if self.moving else .075))
        if fast:
            threshold = max(3.*noise, .00005 if self.moving else .00009)
        if not self.moving and noise > .075*band:
            # Confirm motion across groups of frames in noisy depth data.
            # An endpoint spike can tilt a fit while both medians stay put.
            shift = np.linalg.norm(np.median(points[-3:], axis=0)-np.median(points[:3], axis=0))
            if len(t) < 7 or shift < 3.*noise:
                return filtered, np.zeros(3)
        self.moving = travel > threshold
        if not self.moving:
            return filtered, np.zeros(3)
        if self.adaptive:
            # The regularized local fit is more reliable on slow ramps. Only
            # spend prediction authority when recent travel needs it, and
            # reject a periodic fit that disagrees with the recent samples.
            load = max(travel/span, .4*np.linalg.norm(coefficients[2]))
            weight = np.clip((load-.042)/.022, 0., 1.)
            # Depth scatter larger than the fine tracking tolerance is not
            # evidence for a faster turn. Retain the regularized fit there.
            weight *= np.clip(1.-noise/.001, 0., 1.)
            if weight > 0.:
                local = self._adaptive_fit(t, points, coefficients)
                repeated = self._oscillation() if self.config.get('periodic_fit', True) else None
                if repeated is not None:
                    disagreement = np.linalg.norm(repeated[0]-points[-1])
                    trust = np.clip(1.-disagreement/.0015, 0., 1.)
                    local[:3] += trust*(np.asarray(repeated)-local[:3])
                coefficients += weight*(local-coefficients)
        if fast and self.onset is not None and span <= .30:
            start = np.linalg.lstsq(design[:, :3], points, rcond=None)[0]
            if (np.linalg.norm(start[2]) < .20 and np.linalg.norm(start[1]) < .035
                    and np.linalg.norm(design[:, :3] @ start-points, axis=1).max() < .00012):
                coefficients[:3] = start
        position, velocity, accel, _ = coefficients
        if fast and self.rotation_motion is not None:
            rates = self._tilt_rates(normal_history)
            if rates is not None:
                velocity, accel = rates
        magnitude = np.linalg.norm(accel)
        confidence = np.clip(1.-4.*noise/max(magnitude*span**2, 1e-12), 0., 1.)
        self.acceleration = accel*min(confidence, self.config['linear_acceleration_mps2']/max(magnitude, 1e-12))
        delta = position-filtered
        position = filtered + delta*min(1., band/max(np.linalg.norm(delta), 1e-12))
        gain = self.config['feedforward_gain']
        self.acceleration *= gain
        speed = max(np.linalg.norm(velocity), 1e-12)
        return position, velocity*(gain*min(1., self.config['feedforward_max_mps']/speed))


def stamp_seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read_pose(pose):
    p, q = pose.position, pose.orientation
    return matrix([p.x, p.y, p.z, q.x, q.y, q.z, q.w])


class ExposureJoints:
    """Read-only dense joint samples, never a source of execution feedback."""
    def __init__(self, model):
        from servo_tracking.core import FreshJoints
        self.latest = FreshJoints()
        self.model = model
        self.samples = deque(maxlen=64)

    def record(self, msg):
        stamp = stamp_seconds(msg)
        previous = self.latest.stamp
        self.latest.update(msg.name, msg.position, stamp)
        if self.latest.error:
            self.samples.clear()
        elif stamp > previous:
            self.samples.append((stamp, self.latest.q))

    def narrow(self, bracket, stamp):
        # Fill holes only inside the trusted feedback bracket. No future
        # extrapolation or extension of the control feedback deadline.
        if len(bracket) != 2 or bracket[1][0] == stamp:
            return bracket
        before, after = bracket
        for ts, q in reversed(self.samples):
            if ts <= before[0]:
                break
            if ts >= after[0]:
                continue
            if ts == stamp:
                return [(ts, matrix(self.model.pose(q)))]
            if ts < stamp:
                before = ts, matrix(self.model.pose(q))
                break
            after = ts, matrix(self.model.pose(q))
        return [before, after]


class ExposureReader(ExposureJoints):
    """Take a bounded, nonblocking batch only when a bracket needs it."""
    def __init__(self, owner, topic, model):
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        super().__init__(model)
        self.node = Node('visual_exposure_history', context=owner.context,
                         namespace=owner.get_namespace(), use_global_arguments=False,
                         enable_rosout=False, start_parameter_services=False)
        self.sub = self.node.create_subscription(JointState, owner.resolve_topic_name(topic), self.record, 32)

    def narrow(self, bracket, stamp):
        if len(bracket) == 2 and bracket[1][0] != stamp:
            # As in rclpy.wait_for_message, but never wait. The dedicated
            # subscription is owned only by this reader and is not spun.
            with self.sub.handle:
                for _ in range(32):
                    item = self.sub.handle.take_message(self.sub.msg_type, self.sub.raw)
                    if item is None:
                        break
                    self.record(item[0])
        return super().narrow(bracket, stamp)

    def close(self):
        self.node.destroy_node()


class Observations:
    def __init__(self, frame, cfg):
        self.frame, self.cfg = frame, cfg
        self.feedback = deque(maxlen=256)
        self.exposure_joints = None
        self.last_input = 0.
        self.last_delayed = None
        self.pending = None

    def receive(self, msg, now, received):
        cg = read_pose(msg.pose)
        if cg[2, 3] <= 0:
            raise ValueError('棋盘位姿深度无效')
        self.receive_target(msg.header.frame_id, stamp_seconds(msg), chessboard_target(cg, self.cfg), now, received)

    def receive_target(self, frame, stamp, target: CameraTarget, now, received):
        if frame != self.frame:
            raise ValueError(f'观测坐标系不匹配：收到 {frame}，期望 {self.frame}')
        age_ms = (now-stamp)*1000
        if not 0 < stamp <= now:
            raise ValueError(f'观测曝光时间无效，图像年龄 {age_ms:.0f} ms')
        if stamp <= self.last_input:
            raise ValueError('重复或乱序图像')
        self.last_input = stamp
        max_age = self.cfg['max_age_s']
        if now-stamp > max_age:
            self.last_delayed = (stamp, received)
            raise ValueError(f'观测已过期 {age_ms:.0f} ms，允许 {max_age*1000:.0f} ms')
        self.pending = (stamp, received, target)

    def delayed_stream_alive(self, after, now, received_now):
        if self.last_delayed is None:
            return False
        stamp, received = self.last_delayed
        limit = self.cfg['tracking_loss_timeout_s']
        return (stamp > after and 0 <= now-stamp <= limit and
                0 <= received_now-received <= limit)

    def match(self, now, monotonic):
        if self.pending is None:
            return None
        stamp, received, target = self.pending
        if not (0 <= now-stamp <= self.cfg['max_age_s'] and
                0 <= monotonic-received <= self.cfg['max_age_s']):
            self.pending = None
            raise ValueError('观测已过期')
        if not self.feedback or self.feedback[-1][0] < stamp:
            return None
        self.pending = None
        # Only the two adjacent samples need SO(3) validation and interpolation.
        history = self.feedback
        i = len(history)-1
        while i > 0 and history[i-1][0] >= stamp:
            i -= 1
        bracket = [history[i]] if i == 0 else [history[i-1], history[i]]
        if self.exposure_joints is not None:
            bracket = self.exposure_joints.narrow(bracket, stamp)
        be, info = interpolate_transform(bracket, stamp, self.cfg['max_feedback_gap_s'])
        return stamp, received, be, target, info['bracket_gap_s']
