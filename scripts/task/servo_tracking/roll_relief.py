"""One-dimensional constrained secondary task for an offset TCP in normal alignment."""
import numpy as np
from scipy.spatial.transform import Rotation
from .clearance import SELF_THRESHOLD, BUFFER, AVOID_BAND


class RollRelief:
    """Keep the primary linear velocity and both transverse angular rates invariant."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.idle('reset')

    def idle(self, reason):
        self.previous = np.zeros(6)
        self.reason = reason

    def solve(self, nominal, jac, rotation, lower, upper, room_low, room_high, config, scale, clearance=None):
        """Minimize weighted outward velocity along the single exact null direction.

        The feasible set is a scalar interval. Its projection gives the constrained
        minimum without iterating or inverting a possibly singular wrist Jacobian.
        """
        def skip(reason):
            self.idle(reason)
            return nominal

        if not np.any(nominal):
            return skip('stationary')
        if self.anchor is None:
            self.anchor = rotation.copy()
        band = np.deg2rad(18.)
        signed = np.clip(1.-room_low/band, 0., 1.)-np.clip(1.-room_high/band, 0., 1.)
        risk = 0. if clearance is None else np.clip(
            1.-(clearance.distance-SELF_THRESHOLD-BUFFER)/AVOID_BAND, 0., 1.)
        if not risk and not np.any(signed) and not np.any(self.previous):
            return skip('clear')
        task = np.vstack((jac[:3], config['dls_rotation_weight']*rotation[:, :2].T @ jac[3:]))
        try:
            _, singular, vt = np.linalg.svd(task, full_matrices=True)
        except np.linalg.LinAlgError:
            return skip('svd')
        if singular[-1] < max(1e-5, singular[0]*1e-4):
            return skip('rank')
        n = vt[-1]
        # A full wrist singularity may allow large joint travel for negligible
        # roll. Suppress this direction instead of amplifying it.
        rate = rotation[:, 2] @ jac[3:]
        leverage = float(rate @ n)
        if abs(leverage) < .12:
            return skip('wrist')
        relative = Rotation.from_matrix(self.anchor.T @ rotation).as_quat()
        if np.hypot(relative[2], relative[3]) < .5:
            return skip('swing')
        roll = 2.*np.arctan2(relative[2], relative[3])
        roll = np.arctan2(np.sin(roll), np.cos(roll))
        # Limit the extra roll rate, and reserve travel for stopping total roll.
        cap = min(.10*scale, .25*np.linalg.norm(nominal))
        horizon = max(config['command_timeout'], config['trajectory_horizon'])
        remaining = np.deg2rad(15.)
        base = float(rate @ nominal)
        lo = max(-cap, (-remaining-roll)/horizon-base)
        hi = min(cap, (remaining-roll)/horizon-base)
        if lo > hi:
            return skip('roll')
        # Bound change of the secondary velocity. Guard controls the final sum.
        delta = .25*config['joint_acceleration']/config['rate']
        low = np.maximum(lower-nominal, self.previous-delta)
        high = np.minimum(upper-nominal, self.previous+delta)
        a, b = np.r_[low, lo], np.r_[high, hi]
        direction = np.r_[n, leverage]
        nz = abs(direction) > 1e-10
        if np.any(a>b) or np.any((~nz) & ((a>0.) | (b<0.))):
            return skip('infeasible')
        x, y = a[nz]/direction[nz], b[nz]/direction[nz]
        left, right = np.max(np.minimum(x,y)), np.min(np.maximum(x,y))
        if left > right:
            return skip('infeasible')
        # Weighted least squares for inward motion, minimal spin and continuity.
        weights = signed**2
        target = .08*scale*signed
        optimum = (n @ (weights*(target-nominal)) + .04*(n @ self.previous)) / (
            weights @ (n*n) + .04 + .015*leverage**2)
        # Project the distance gradient into the same feasible one-dimensional
        # interval. Do not let limit relief reduce clearance in the warning band.
        avoiding = False
        if risk:
            gain = clearance.gradient @ n
            if abs(gain) > 1e-6:
                desired = max(0., .002*risk-clearance.gradient @ nominal)
                required = risk*desired/gain
                if gain*optimum < gain*required:
                    optimum = required
                    avoiding = True
                if gain*np.clip(optimum, left, right) < 0.:
                    return skip('clearance')
        step = n*np.clip(optimum, left, right)
        candidate = nominal+step
        if (np.linalg.norm(task @ step) > 1e-9 or np.any(candidate < lower-1e-10)
                or np.any(candidate > upper+1e-10) or not np.all(np.isfinite(candidate))
                or np.linalg.norm(jac[3:] @ candidate) > scale*config['control']['angular_speed']):
            return skip('bounds')
        self.previous = step
        self.reason = ('avoiding' if avoiding else 'active') if np.linalg.norm(step) > 1e-8 else 'no_leverage'
        return candidate
