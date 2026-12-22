"""Five-dimensional tracking with a single joint-space feasible set."""
from functools import lru_cache
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .joint_qp import constrained_jog
from .cartesian_control import TRACKING_MODES
from .kinematics import RobotModel, vector
from .task_priority import TaskPriority, signed_twist
from ..joint_bounds import braking_speed
from .geometry import matrix


class KinematicsCache:
    """Reuse identical feedback/queue FK & Jacobians in one visual backend.

    Exact keys only. Never round joint angles or share mutable arrays with
    the caller. The calibration belongs to the backend's fixed model.
    """
    def __init__(self, model):
        self.model = model
        if type(model) is RobotModel:
            # The same measured q is used for the TCP, its optical transform
            # and a 6x6 Jacobian. Evaluate all revolute rotations in one call.
            self.axes = np.empty((6, 3))
            for _, axis, index in model.chain:
                if index is not None:
                    self.axes[index] = axis
            self._chain = lru_cache(maxsize=8)(self._forward)
            self._pose = lru_cache(maxsize=8)(self._tcp)
            self._jacobian = lru_cache(maxsize=8)(self._geometric)
        else:
            self._pose = lru_cache(maxsize=4)(model.pose)
            self._jacobian = lru_cache(maxsize=4)(model.jacobian)

    def _forward(self, q):
        rotations = Rotation.from_rotvec(vector(q, 6)[:, None]*self.axes).as_matrix()
        step = np.eye(4)
        frame = np.eye(4)
        joints = np.empty((6, 4, 4))
        for origin, _, index in self.model.chain:
            frame = frame @ origin
            if index is not None:
                joints[index] = frame
                step[:3, :3] = rotations[index]
                frame = frame @ step
        return frame, joints

    def _tcp(self, q):
        frame, _ = self._chain(q)
        return np.concatenate((frame[:3, 3], Rotation.from_matrix(frame[:3, :3]).as_quat()))

    def _geometric(self, q):
        frame, joints = self._chain(q)
        axes = (joints[:, :3, :3] @ self.axes[:, :, None])[:, :, 0]
        linear = np.cross(axes, frame[:3, 3]-joints[:, :3, 3])
        return np.vstack((linear.T, axes.T))

    def __getattr__(self, name):
        return getattr(self.model, name)

    def pose(self, q):
        return self._pose(tuple(q)).copy()

    def jacobian(self, q):
        return self._jacobian(tuple(q)).copy()


class FiveAxisQP(TaskPriority):
    """Task and safety planes use the same timestamped, offset-TCP Jacobian."""

    def solve_five_axis(self, jac, twist, actual, lower, upper, prior_room, config, scale, period,
                     relief, clearance, view, workspace, *, reference_error=None):
        started = time.perf_counter()
        tcp = matrix(actual)
        rotation = tcp[:3, :3]
        if self.anchor is None:
            self.anchor = rotation.copy()
        roll = signed_twist(self.anchor.T @ rotation)
        dt = 1./config['rate']
        if period is not None and 0. < period < config['command_timeout']:
            dt = min(period, 2.*dt)
        delta = config['joint_acceleration']*dt
        # An ideal multi-rate executor may reserve part of the slew range
        # for the jerk-limited transition to a newly fitted camera target.
        delta = min(delta, getattr(self, 'slew_budget', np.inf))
        low = np.maximum(lower, self.previous-delta)
        high = np.minimum(upper, self.previous+delta)
        # Leave extra reaction time before the physical stopping box narrows.
        # Only tighten the feasible box. A genuinely empty box must still brake.
        ctrl = config['control']
        conflict = np.flatnonzero(low > high)
        proactive = False
        if not conflict.size and ctrl.get('joint_command_mode') in TRACKING_MODES:
            horizon = config['command_timeout'] + .5*np.max(abs(self.previous))/config['joint_acceleration']
            # A preferred speed taper must remain reachable within this tick.
            # Use the remaining stopping room, not the raw encoder position.
            # J4 needs earlier braking through the wrist singularity. The longer
            # horizon affects only motion toward the corresponding boundary.
            lookahead = np.full(6, 2.*horizon)
            lookahead[3] = 5.*horizon
            if getattr(self, 'axis_limits', False):
                # Allow for the in-flight command and jerk ramp before the
                # stopping box catches a rapidly approaching wrist.
                lookahead += ctrl.get('tracking_response_s', 0.) + config['joint_acceleration']/ctrl['joint_jerk_limit']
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
            if reference_error is not None:
                # Slow the direction that increases command lead. Do not change
                # physical room used by collision avoidance or null-space relief.
                limit = ctrl['mit_following_error_rad']
                fraction = np.clip((.9-np.abs(reference_error)/limit)/.4, 0., 1.)
                preferred_low = np.maximum(preferred_low, np.minimum(0., low)*np.where(reference_error < 0., fraction, 1.))
                preferred_high = np.minimum(preferred_high, np.maximum(0., high)*np.where(reference_error > 0., fraction, 1.))
            new_low = np.minimum(high, np.maximum(low, preferred_low))
            new_high = np.maximum(low, np.minimum(high, preferred_high))
            proactive = bool(np.any(new_low > low) or np.any(new_high < high))
            low, high = new_low, new_high
        # Free roll: damp only instantaneous spin around the current tool Z.
        # The diagnostic anchor must not affect feasibility or the objective.
        rate = rotation[:, 2] @ jac[3:]
        planes, caps = [], []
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
            tilt = rotation[:, :2].T
            weight = getattr(self, 'tilt_weight', .14)  # m/rad, retain the joint tilt objective
            spin_weight = .025
            design, goal = np.empty((12, 6)), np.empty(12)
            design[:3], design[3:5] = jac[:3], weight*tilt @ jac[3:]
            design[5], design[6:] = spin_weight*rate, .009*np.eye(6)
            goal[:3], goal[3:5] = twist[:3], weight*(tilt @ twist[3:])
            goal[5], goal[6:] = 0., .009*self.previous
            if relief is not None:
                free = np.linalg.solve(design.T @ design, design.T @ goal)
                preferred = relief.solve(free, jac, rotation, lower, upper, *prior_room, config, scale, clearance)
                goal[5] += spin_weight*(rate @ (preferred-free))
            # Add separating planes only when a nonlinear constraint binds.
            # All constraints are verified again on the actual solution.
            checks = () if getattr(self, 'axis_limits', False) else (
                (slice(3), 'linear_speed'), (slice(3, 6), 'angular_speed'))
            for _ in range(5):
                velocity, count = constrained_jog(design, goal, low, high, planes, caps)
                iterations += count
                motion = jac @ velocity
                changed = False
                for part, name in checks:
                    speed = np.linalg.norm(motion[part])
                    if speed > scale*ctrl[name]+1e-8:
                        planes.append((motion[part]/speed) @ jac[part])
                        caps.append(scale*ctrl[name]*.999)
                        changed = True
                if view is not None:
                    camera, corners = view
                    room = (camera.joint_scale_at(corners, tcp, motion) if hasattr(camera, 'joint_scale_at')
                            else camera.joint_scale(corners, actual, motion))
                    if room < 1.:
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

    # Keep the original entry point for older callers.
    solve_visual = solve_five_axis
