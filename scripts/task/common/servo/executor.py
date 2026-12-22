"""Discrete ideal MoveJ plant. Real commands still go through Guard and the official SDK."""
import numpy as np
from .kinematics import joint_speed_limits, vector
from .joint_velocity import movej_position
from .velocity import stopping_envelope

HZ = 200
DT = 1. / HZ
UNIT = np.deg2rad(.001)


class PositionSteps:
    """Constrain the first three differences of the encoded positions, from rest."""

    def __init__(self, config):
        self.speed = joint_speed_limits(config)
        self.max_accel = int(config['joint_acceleration']*DT**2/UNIT)
        self.max_jerk = int(config['control']['joint_jerk_limit']*DT**3/UNIT)
        if min(self.max_accel, self.max_jerk) < 1:
            raise ValueError('当前分辨率和周期无法从静止起步')
        self.delta = np.zeros(6, dtype=np.int64)
        self.accel = np.zeros(6, dtype=np.int64)

    def advance(self, velocity, *, sparse=False, sampled=False):
        desired = vector(velocity, 6)*DT/UNIT
        if sampled and not sparse and self.max_jerk == 1:
            # At 30 Hz a frame spans 6-7 steps. An acceleration above five
            # counts cannot unwind before a new frame may arrive. Account for
            # the unavoidable extra velocity before applying the hard box.
            excess = np.maximum(0, np.abs(self.accel)-5)
            desired -= np.sign(self.accel)*excess*(excess+1)/2.
        low = np.maximum(-self.max_accel, self.accel-self.max_jerk)
        high = np.minimum(self.max_accel, self.accel+self.max_jerk)
        change = np.rint(desired-self.delta)
        if sparse and self.max_jerk == 1:
            # A change of n ticks/period² needs n+(n-1)+...+1 remaining
            # velocity ticks, including today's step, to coast without overshoot.
            change = np.sign(change)*np.rint((np.sqrt(1.+8.*abs(change))-1.)/2.)
        accel = np.clip(change, low, high).astype(np.int64)
        delta = self.delta+accel
        if np.any(abs(delta)*UNIT/DT > self.speed):
            raise ValueError('量化后关节速度超限')
        self.accel, self.delta = accel, delta
        return UNIT*delta


class IdealPositionExecutor:
    def __init__(self, config, model, reserve):
        self.config, self.model, self.reserve = config, model, reserve
        self.steps = PositionSteps(config)

    def issue(self, q, velocity, previous, be, clearance, view_constraint, *, sparse=False, sampled=False):
        delta = self.steps.advance(velocity, sparse=sparse, sampled=sampled)
        command = movej_position(q+delta, self.model.lower, self.model.upper)
        if np.max(abs(command-q-delta)) > 1e-12:
            raise ValueError('MoveJ 编码改变了步长')
        self.model.check_joints(command, self.config['joint_margin'])
        issued = delta/DT
        stop = stopping_envelope(command, self.model, self.config, j4_reserve=self.reserve,
                                 motion=[(command, issued, self.config['command_timeout'])])
        if stop.hold or stop.braking:
            raise ValueError('制动余量不足 ' + (stop.hold or stop.braking))
        realized = self.model.jacobian(q) @ issued
        if clearance.approach_scale(issued, previous, self.config) < 1.:
            raise ValueError('量化后违反间隙约束')
        if view_constraint is not None:
            view, corners = view_constraint
            if view.joint_scale_at(corners, be, realized) < 1.:
                margin = view.predicted_margin(corners, be, realized)
                raise ValueError(f'量化后违反视野约束，预测余量 {margin:.3f} px')
        return command, issued, realized
