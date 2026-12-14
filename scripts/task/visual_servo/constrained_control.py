"""Five-dimensional visual tracking with a single joint-space feasible set."""
from functools import lru_cache
import time

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.joint_qp import constrained_jog
from servo_tracking.task_priority import ROLL_LIMIT, TaskPriority
from scripts.tools.gamepad_control.motion import braking_speed
from .geometry import matrix


class KinematicsCache:
    """Reuse identical feedback/queue FK & Jacobians in one visual backend.

    Exact keys only. Never round joint angles or share mutable arrays with
    the caller. The calibration belongs to the backend's fixed model.
    """
    def __init__(self, model):
        self.model = model
        self._pose = lru_cache(maxsize=4)(model.pose)
        self._jacobian = lru_cache(maxsize=4)(model.jacobian)

    def __getattr__(self, name):
        return getattr(self.model, name)

    def pose(self, q):
        return self._pose(tuple(q)).copy()

    def jacobian(self, q):
        return self._jacobian(tuple(q)).copy()


class VisualQP(TaskPriority):
    """Task and safety planes use the same timestamped, offset-TCP Jacobian."""

    def solve_visual(self, jac, twist, actual, lower, upper, prior_room, config, scale, period,
                     relief, clearance, view, workspace):
        started = time.perf_counter()
        tcp = matrix(actual)
        rotation = tcp[:3, :3]
        if self.anchor is None:
            self.anchor = rotation.copy()
        relative = Rotation.from_matrix(self.anchor.T @ rotation).as_quat()
        if np.hypot(relative[2], relative[3]) < 1e-7:
            raise ValueError('工具轴反向，无法确定滚转参考')
        roll = 2.*np.arctan2(relative[2], relative[3])
        roll = np.arctan2(np.sin(roll), np.cos(roll))
        dt = 1./config['rate']
        if period is not None and 0. < period < config['command_timeout']:
            dt = min(period, 2.*dt)
        delta = config['joint_acceleration']*dt
        low = np.maximum(lower, self.previous-delta)
        high = np.minimum(upper, self.previous+delta)
        # Leave extra reaction time before the physical stopping box narrows.
        # Only tighten the feasible box. A genuinely empty box must still brake.
        ctrl = config['control']
        conflict = np.flatnonzero(low > high)
        proactive = False
        if not conflict.size and ctrl.get('joint_command_mode') == 'mit_tracking':
            horizon = config['command_timeout'] + .5*np.max(abs(self.previous))/config['joint_acceleration']
            # A preferred speed taper must remain reachable within this tick.
            # Use the remaining stopping room, not the raw encoder position.
            # J4 needs earlier braking through the wrist singularity. The longer
            # horizon affects only motion toward the corresponding boundary.
            lookahead = np.full(6, 2.*horizon)
            lookahead[3] = 5.*horizon
            if getattr(self, 'preview_braking', False):
                # Sim-only stress model: one 5 ms sample skew over a 10 ms
                # derivative window can inflate speed by 1.5x. Reserve the
                # excess cubic-stop travel, only on the approaching side.
                lookahead += 2*ctrl.get('tracking_response_s', 0.)
                outward = np.abs(self.previous)
                extra = .75*(1.5**2-1.)*outward/config['joint_acceleration']
                extra += .5*config['command_timeout']
                lookahead += np.clip((outward-.3)/.3, 0., 1.)*extra
            preferred_low = -np.maximum(prior_room[0], 0.)/lookahead
            preferred_high = np.maximum(prior_room[1], 0.)/lookahead
            # In the final 0.5 rad of usable J4 room, taper the outward
            # request quadratically. This leaves headroom for the measured
            # stopping envelope to shrink faster than one velocity slew step.
            for bound, room in ((preferred_low, prior_room[0]), (preferred_high, prior_room[1])):
                bound[3] *= min(1., max(0., room[3])/.5)
            new_low = np.clip(preferred_low, low, high)
            new_high = np.clip(preferred_high, low, high)
            proactive = bool(np.any(new_low > low) or np.any(new_high < high))
            low, high = new_low, new_high
        horizon = max(config['command_timeout'], config['trajectory_horizon'])
        z, anchor = rotation[:, 2], self.anchor[:, 2]
        rate = (z+anchor) @ jac[3:]/max(1e-8, 1.+anchor @ z)
        planes = [rate, -rate]
        caps = [max(0., ROLL_LIMIT-roll)/horizon, max(0., ROLL_LIMIT+roll)/horizon]
        if clearance is not None:
            planes.append(-clearance.gradient)
            caps.append(clearance.closing_limit(np.maximum(abs(low), abs(high)), self.previous, config))
        if workspace is not None:
            minimum, maximum, queued = workspace
            position = actual[:3]
            acceleration = ctrl['linear_acceleration']*scale
            for sign, room in ((1., maximum-np.maximum(position, queued)),
                               (-1., np.minimum(position, queued)-minimum)):
                planes.extend(sign*jac[:3])
                caps.extend(braking_speed(d, acceleration, config['command_timeout']) for d in room)
        state, reason, iterations, view_limited = 'solved', '', 0, False
        try:
            if conflict.size:
                raise ValueError('关节速度与加速度区间无交集：' + '、'.join(f'J{i+1}' for i in conflict))
            # The null-space optimizer proposes spin only. No secondary
            # velocity is added after solving the combined constraints.
            spin = np.clip(-2.*(roll-np.clip(roll, -.065, .065)), -.20, .20)
            tilt = rotation[:, :2].T
            weight = .14  # m/rad, comparable to the visual standoff
            task = np.vstack((jac[:3], weight*tilt @ jac[3:]))
            rhs = np.concatenate((twist[:3], weight*(tilt @ twist[3:])))
            spin_weight = .025
            design = np.vstack((task, spin_weight*rate, .009*np.eye(6)))
            goal = np.concatenate((rhs, [spin_weight*spin], .009*self.previous))
            if relief is not None:
                free = np.linalg.solve(design.T @ design, design.T @ goal)
                preferred = relief.solve(free, jac, rotation, lower, upper, *prior_room, config, scale, clearance)
                goal[5] += spin_weight*(rate @ (preferred-free))
            # Add separating planes only when a nonlinear constraint binds.
            # All constraints are verified again on the actual solution.
            for _ in range(5):
                velocity, count = constrained_jog(design, goal, low, high, planes, caps)
                iterations += count
                motion = jac @ velocity
                changed = False
                for part, name in ((slice(3), 'linear_speed'), (slice(3, 6), 'angular_speed')):
                    speed = np.linalg.norm(motion[part])
                    if speed > scale*ctrl[name]+1e-8:
                        planes.append((motion[part]/speed) @ jac[part])
                        caps.append(scale*ctrl[name]*.999)
                        changed = True
                if view is not None:
                    camera, corners = view
                    if camera.joint_scale(corners, actual, motion) < 1.:
                        view_limited = True
                        normals, bounds = camera.constraints(corners, tcp, motion)
                        planes.extend(normals @ jac)
                        caps.extend(bounds)
                        changed = True
                if not changed:
                    break
            else:
                raise ValueError('未满足视野或速度限制')
        except (np.linalg.LinAlgError, ValueError) as exc:
            # Invalid/infeasible command. Withdraw the jog. Guard independently
            # applies its coordinated physical acceleration and jerk envelope.
            state, reason = 'brake', str(exc)
            velocity = np.zeros(6)
            if relief is not None:
                relief.idle('braking')
        self.metrics = dict(state=state, reason=reason, solver='joint_qp', iterations=iterations,
            view_limited=view_limited, roll_deg=float(np.rad2deg(roll)), task_request=twist.tolist(),
            achieved=(jac @ velocity).tolist(), solve_ms=(time.perf_counter()-started)*1000.,
            acceleration_limited=bool(np.any(abs(velocity-self.previous) >= delta-1e-8)))
        self.metrics['proactive_limit'] = proactive
        if state == 'brake':
            self.metrics['conflict_joints'] = (conflict+1).tolist()
            self.metrics['bounds'] = dict(previous=self.previous.tolist(), delta=float(delta),
                velocity_min=lower.tolist(), velocity_max=upper.tolist(),
                effective_min=low.tolist(), effective_max=high.tolist(),
                room_min_rad=prior_room[0].tolist(), room_max_rad=prior_room[1].tolist())
        return velocity
