"""Joint-velocity feasibility for human jogging. No command or device I/O."""
from dataclasses import dataclass, field
import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.core import joint_speed_limits, SERVO_MAX_EXPECTED_LATENCY_S
from scripts.task.servo_tracking.joint_qp import constrained_jog


def queue_fraction(twist, lead, horizon, dt):
    """Both components of a mixed gesture wait for the same segment."""
    speed = np.linalg.norm(twist[:3])
    return float(np.clip((speed*horizon-lead)/(speed*dt), 0., 1.)) if speed else 1.


def brake(previous, delta):
    peak = np.max(np.abs(previous))
    return previous * max(0., 1.-delta/max(peak, 1e-12))


def rooms(model, q, reference, queued, margin, acceleration):
    low, high = np.minimum(q, reference), np.maximum(q, reference)
    if queued is not None:
        tail, dq, reaction = queued
        stopped = tail+dq*(reaction+.5*np.max(abs(dq))/acceleration)
        low = np.minimum(low, np.minimum(tail, stopped))
        high = np.maximum(high, np.maximum(tail, stopped))
    return np.maximum(0., low-model.lower-margin), np.maximum(0., model.upper-margin-high)


@dataclass
class JogPlanner:
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(6))
    anchor: np.ndarray | None = None
    info: dict = field(default_factory=dict)

    def reset(self):
        self.acceleration.fill(0.)
        self.info.clear()

    def solve(self, model, q, reference, desired, previous, dt, cfg, gp, queued,
              policy, forecast, scale, *, latched=0, predictive=True):
        """Reduced QP. Preserve the vetted direction plus exact task-null motion."""
        a = cfg['joint_acceleration']
        latency = SERVO_MAX_EXPECTED_LATENCY_S + gp['input_filter_time_constant_s'] + 1./gp['control_rate_hz']
        delta = a*dt
        previous = np.asarray(previous)
        low, high = rooms(model, q, reference, queued, cfg['joint_margin'], a)
        if latched:
            room = high if latched > 0 else low
            idx = abs(latched)-1
            if room[idx] <= np.deg2rad(.3):
                room[idx] = 0.
        speed = joint_speed_limits(cfg)
        def allowed(room):
            return np.minimum(speed, np.sqrt((a*latency)**2+2*a*room)-a*latency)
        floor, ceiling = -allowed(low), allowed(high)
        lower = np.maximum(floor, previous-delta)
        upper = np.minimum(ceiling, previous+delta)
        peak = np.max(np.abs(desired))
        out = np.where(desired > 0, high, low)
        times = np.divide(out, abs(desired), out=np.full(6,np.inf), where=abs(desired)>1e-8)
        j = int(np.argmin(times))
        self.info = dict(policy=policy, limiting_axis=j+1 if np.isfinite(times[j]) else 0,
                         room_deg=float(np.rad2deg(out[j])), relief_rad_s=0.,
                         time_to_margin_s=float(times[j]) if np.isfinite(times[j]) else None)
        def slowing(reason):
            self.info['fallback'] = reason
            forecast.constraint = forecast.constraint or reason
            forecast.speed_fraction = 0.
            return brake(previous, delta)
        if not np.isfinite(peak):
            raise ValueError('无效点动请求')
        if peak <= 1e-10 or np.any(lower > upper):
            return slowing('关节制动距离' if peak else '等待轨迹')
        # Exact constraint along a ray; a common scale retains the TCP direction.
        basis = np.asarray(desired)[:, None]
        cost, goal = np.ones((1,1)), np.ones(1)
        low_x, high_x = np.zeros(1), np.ones(1)
        planes, bounds = [], []
        if policy != 'strict' and self.anchor is not None and forecast.speed_fraction > 1e-9:
            jac = model.jacobian(reference)
            rot = model.transforms(reference)[0,:3,:3]
            rate = rot.T @ jac[3:]
            task = jac[:3] if policy == 'position' else np.vstack((jac[:3], cfg['dls_rotation_weight']*rate[:2]))
            _, sv, vt = np.linalg.svd(task, full_matrices=True)
            null = vt[len(task):].T
            # No independent null-space motion if the primary command vanishes.
            cap = min(.10*scale, .25*peak)
            if sv[-1] > max(1e-5,sv[0]*1e-4) and (policy == 'position' or abs((rate[2]@null).item()) >= .12):
                look = latency + peak/a if predictive else 0.
                band = np.deg2rad(18. if predictive else 5.)
                risk = np.clip(1.-(low+look*np.minimum(0.,desired))/band,0.,1.) - np.clip(
                    1.-(high-look*np.maximum(0.,desired))/band,0.,1.)
                if np.any(risk):
                    basis = np.column_stack((desired,null))
                    n = null.shape[1]
                    low_x, high_x = np.r_[0.,np.full(n,-cap)], np.r_[1.,np.full(n,cap)]
                    # Relative angle budget is anchored across releases, never per tick.
                    error = Rotation.from_matrix(self.anchor.T@rot).as_rotvec()
                    angles = np.deg2rad([gp['tilt_budget_deg']]*2+[gp['roll_budget_deg']])
                    horizon = max(.15,latency+np.max(abs(previous))/a)
                    angular = rate@basis
                    planes.extend([angular,-angular])
                    bounds.extend([np.maximum(0.,angles-error)/horizon,np.maximum(0.,angles+error)/horizon])
                    # Bound null contribution by achieved progress, not requested speed.
                    for sign in (-1,1):
                        planes.append(np.column_stack((-np.full(n,cap),sign*np.eye(n))))
                        bounds.append(np.zeros(n))
                    cost = np.vstack((np.diag([4.]+[.22]*n), abs(risk)[:,None]*basis))
                    goal = np.r_[4., np.zeros(n), abs(risk)*risk*.08*scale]
        planes.extend([basis,-basis])
        # Jerk box is subordinate to braking and release, including sign changes.
        change = gp['joint_jerk']*dt
        jerk_low = np.maximum(lower, previous+dt*(self.acceleration-change))
        jerk_high = np.minimum(upper, previous+dt*(self.acceleration+change))
        normals = np.vstack(planes)
        for lo, hi in ((jerk_low, jerk_high),(lower,upper)):
            if np.any(lo>hi):
                continue
            try:
                x, iterations = constrained_jog(cost, goal, low_x, high_x, normals,
                                                np.concatenate(bounds+[hi,-lo]))
            except (ValueError,np.linalg.LinAlgError):
                continue
            if (np.all(np.isfinite(x)) and np.all(x >= low_x-1e-10) and np.all(x <= high_x+1e-10)
                    and np.all(normals @ x <= np.concatenate(bounds+[hi,-lo])+1e-9)):
                break
        else:
            return slowing('换向制动')
        velocity = basis@x
        self.info.update(iterations=iterations, jerk_limited=bool(lo is jerk_low),
                         relief_rad_s=float(np.linalg.norm(velocity-desired*x[0])))
        if x[0] < .99999:
            forecast.speed_fraction *= max(0.,float(x[0]))
            if np.any(desired>ceiling+1e-10) or np.any(desired<floor-1e-10):
                ratio = np.divide(np.where(desired>0,ceiling,-floor),abs(desired),
                                  out=np.full(6,np.inf),where=abs(desired)>1e-10)
                axis = int(np.argmin(ratio))
                forecast.limiting_joint = axis+1
                forecast.bound_direction = (axis+1)*(1 if desired[axis]>0 else -1)
                forecast.constraint = '关节制动距离'
            elif not forecast.constraint:
                forecast.constraint = '加速度平滑'
        if policy != 'strict' and self.anchor is not None:
            # Verify finite motion at both half and full step, including true TCP offset.
            fractions = np.array([[.5*dt],[dt]])
            segments = np.vstack((fractions*velocity, fractions*(desired*x[0])))
            poses = model.transforms(reference+segments)
            pose, nominal = poses[:2], poses[2:]
            deviation = np.max(np.linalg.norm(pose[:,:3,3]-nominal[:,:3,3],axis=1))
            tilt = cfg['orientation_tolerance'] if policy=='tool_axis' else np.deg2rad(gp['tilt_budget_deg'])
            rel = self.anchor.T @ pose[:,:3,:3]
            angle = np.arccos(np.clip(rel[:,2,2], -1., 1.))
            quat = Rotation.from_matrix(rel).as_quat()
            roll = 2*np.arctan2(abs(quat[:,2]),abs(quat[:,3]))
            if deviation > .00001 or max(angle)>tilt+1e-9 or max(roll)>np.deg2rad(gp['roll_budget_deg'])+1e-9:
                return slowing('姿态辅助余量不足')
        return velocity
