"""Predictive clearance for link3 and the D405 connector, in predictive tracking."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import numpy as np

from .cartesian_control import TRACKING_MODES
from .joint_velocity import brake_duration, MIT_EXPIRY_S

SELF_THRESHOLD = .010
BUFFER = .002
AVOID_BAND = .012


@dataclass
class Clearance:
    distance: float
    gradient: np.ndarray

    def approach_scale(self, velocity, previous, config):
        """Limit closing travel including expiry, smoothing and common cubic stop."""
        closing = -self.gradient @ velocity
        if closing <= 0.:
            return 1.
        return min(1., self.closing_limit(velocity, previous, config)/closing)

    def closing_limit(self, velocity, previous, config):
        a = config['joint_acceleration']
        jerk = config['control']['joint_jerk_limit']
        lag = 2.*a/jerk + 2./config['rate']
        peak = max(np.max(abs(velocity)), np.max(abs(previous))) + a*lag
        horizon = lag + MIT_EXPIRY_S + .5*brake_duration(peak, a, jerk)
        room = max(0., self.distance-SELF_THRESHOLD-BUFFER)
        return room/horizon

    def escape(self, velocity):
        """Only an already Servo-scaled, separating request may leave the warning zone."""
        if self.distance <= 0. or self.distance > SELF_THRESHOLD+.0005:
            raise ValueError('Servo 4 接近碰撞，无法确认连接件避让方向，已停止')
        if self.gradient @ velocity <= 0.:
            return np.zeros(6)
        return velocity/max(1., np.max(abs(velocity))/.10)


class ConnectorProbe:
    def __init__(self, urdf, srdf, *, prefetch=False):
        from _piper_clearance import ConnectorDistance
        self.model = ConnectorDistance(urdf, srdf)
        self.anchor = None
        self.pool = ThreadPoolExecutor(max_workers=1) if prefetch else None
        self.prefetch = prefetch
        self.pending = None

    def prime(self, q):
        """Initialize the ideal plant and its worker outside the timed loop."""
        if self.pool is None:
            self.pool = ThreadPoolExecutor(max_workers=1)
        self._store(q, self.pool.submit(self.model.evaluate, q).result())

    def prepare(self, q):
        """Ideal plant only. Precompute precisely the next synchronous anchor."""
        if self.prefetch or self.pending is not None:
            raise ValueError('理想执行预取与实时反馈预取不能混用')
        if self.anchor is None or np.linalg.norm(q[3:]-self.anchor) < self.radius:
            return
        source = q.copy()
        self.pending = source, self.pool.submit(self.model.evaluate, source)

    def exact(self, q):
        # The native probe has one mutable RobotState.
        if self.pending is not None:
            source, job = self.pending
            result = job.result()
            if np.array_equal(source, q):
                return result
        return self.model.evaluate(q)

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=True)

    def _store(self, q, result):
        distance, gradient = result
        gradient = np.asarray(gradient)
        if not np.isfinite(distance) or not np.isfinite(gradient).all():
            raise ValueError('连接件碰撞距离无效')
        self.anchor = q[3:].copy()
        self.radius = .003 if distance < .014 else .015
        self.distance, self.gradient = distance, gradient

    def sample(self, q):
        # The relative geometry depends only on J4..6. Use a short local
        # linearization to avoid repeating a mesh query on stationary frames.
        wrist = q[3:]
        if self.pending is not None:
            # Never race a second query on the same FCL state or extrapolate
            # outside the cache radius when a background query is late.
            source, future = self.pending
            if future.done() or np.linalg.norm(wrist-self.anchor) >= self.radius:
                self.pending = None
                self._store(source, future.result())
        if self.anchor is None or np.linalg.norm(wrist-self.anchor) >= self.radius:
            self._store(q, self.model.evaluate(q))
        elif (self.pool is not None and self.prefetch and self.pending is None
              and np.linalg.norm(wrist-self.anchor) > .4*self.radius):
            source = q.copy()
            self.pending = source, self.pool.submit(self.model.evaluate, source)
        return Clearance(self.distance+self.gradient[3:] @ (wrist-self.anchor), self.gradient)


def connector_probe(node, *, prefetch=False, vision=False):
    semantic = node.declare_parameter('robot_description_semantic', '').value
    if vision and node.get_parameter('mode').value == 'real' and node.config['control']['hierarchical_ik'] and not semantic:
        raise ValueError('实机视觉预测缺少碰撞模型')
    if (not semantic or (not vision and node.get_parameter('mode').value != 'sim')
            or not node.config['control']['hierarchical_ik']
            or node.config['control']['joint_command_mode'] not in TRACKING_MODES):
        return None
    return ConnectorProbe(node.get_parameter('robot_description').value, semantic, prefetch=prefetch)
