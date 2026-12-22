"""Causal unit-square orientation and separate translation/tilt filters for simulation."""
from collections import deque

import numpy as np


def square_axis(corners, depth_axis):
    """Recover plane orientation from four rays using the shared diagonal midpoint.

    No side length is required. Reject a poor quadrilateral rather than using
    reconstructed depth slopes as a second independent measurement.
    """
    if corners is None or depth_axis is None:
        return None
    pts = np.asarray(corners)
    if pts.shape != (4, 3) or not np.isfinite(pts).all() or np.min(pts[:, 2]) <= 0:
        return None
    rays = pts / pts[:, 2:]
    try:
        ratios = np.linalg.solve(rays[:3].T, rays[3]) * [1., -1., 1.]
    except np.linalg.LinAlgError:
        return None
    if min(ratios) < .4 or max(ratios) > 2.5:
        return None
    points = rays * np.r_[ratios, 1.][:, None]
    a, b = points[[1, 3]] - points[0]
    la, lb = np.linalg.norm(a), np.linalg.norm(b)
    if min(la, lb) < .08 or abs(la-lb) > .025*la or abs(a@b) > .025*la*lb:
        return None
    n = np.cross(a, b)
    n /= np.linalg.norm(n)
    return n if n@depth_axis > .94 else None


def motion_fit(t, values, sigma, length, *, tilt=False, correlated=False):
    """Local Gaussian-process derivatives. Suppress unresolved motion directions."""
    mean = values.mean(0)
    centered = values-mean
    cov = centered.T@centered / len(t)
    power, axes = np.linalg.eigh(cov)
    # Per principal direction, attenuate energy within the sensor noise floor.
    coords = centered@axes
    # Detect slow coherent drift as well as rapid departures from a stationary
    # mean. A high-variance but temporally white direction stays suppressed.
    count = max(1, len(t)//3)
    evidence = np.linalg.norm(np.stack([coords[:count].mean(0), coords[-count:].mean(0)]),
                              axis=0)*np.sqrt(count)/sigma
    weight = np.clip((evidence-1.9)/1.8, 0., 1.)
    if len(t) >= 8:
        departure = abs(coords[-4:].mean(0))*2/sigma
        weight = np.maximum(weight, np.clip((departure-2.2)/1.5, 0., 1.))
    weight = np.maximum(weight, np.clip((power/sigma**2-1.6)/2.8, 0., 1.))
    # Preserve secondary components in compound motion. In the quiet
    # regime avoid turning independent random principal axes into tilt.
    if tilt:
        weight = np.clip((power/sigma**2-1.5)/2.5, 0., 1.)
    excitation = np.clip((power[-1]/sigma**2-15.)/35., 0., 1.)
    if correlated:
        # Preserve minor motion axes only if their variance exceeds the noise
        # floor. A single large translation must not amplify transverse noise.
        weight = np.maximum(weight, excitation*np.clip((power/sigma**2-1.)/3., 0., 1.))
    else:
        weight = np.maximum(weight, .85*excitation)
    if not np.any(weight):
        return mean, np.zeros(3), np.zeros(3)
    decay = length**-2
    kernel = np.exp(-.5*decay*(t[:, None]-t)**2)
    if correlated:
        # D405 centres contain both independent scatter and bursts spanning
        # roughly two exposures. Use elapsed time even when frames drop.
        kernel += .0015*np.exp(-.5*((t[:, None]-t)/.066)**2)
        kernel.flat[::len(t)+1] += .0015
    else:
        kernel.flat[::len(t)+1] += .002
    # Small coherent motions need stronger derivative regularization.
    coeff = np.linalg.solve(kernel, coords)
    slow = (1.-excitation)*np.clip((6.-power/sigma**2)/4., 0., 1.)
    if np.any(slow):
        kernel.flat[::len(t)+1] += .06
        coeff += (np.linalg.solve(kernel, coords)-coeff)*slow
    coeff *= weight
    # Extrapolate only to the exposure. Execution lead belongs to the controller.
    k = np.exp(-.5*decay*t*t)
    rates = np.stack([k, decay*t*k, decay*(decay*t*t-1.)*k])@coeff@axes.T
    rates[0] += mean
    return rates


class SquareMotion:
    def __init__(self, *, correlated=False):
        self.correlated = correlated
        self.history = deque(maxlen=90 if correlated else 60)
        self.quiet_since = None
        self.anchor = None

    def update(self, stamp, center, axis):
        if self.history and not 0 < stamp-self.history[-1][0] <= .12:
            self.history.clear()
            self.quiet_since = self.anchor = None
        self.history.append((stamp, center, axis))
        stamps, points, normals = zip(*self.history)
        if len(stamps) < 2:
            return None
        t = np.asarray(stamps)-stamp
        p, v, a = motion_fit(t, np.asarray(points), .00125, 1. if self.correlated else .91,
                             correlated=self.correlated)
        n, w, alpha = motion_fit(t, np.asarray(normals), .004, .90, tilt=True)
        n /= np.linalg.norm(n)
        w -= n*(w@n)
        alpha -= n*(alpha@n+w@w)
        # Hysteresis on both channels. Never infer rest from a velocity
        # zero-crossing alone. Release on tilt even with a stationary centre.
        quiet = (np.linalg.norm(v) < .0018 and np.linalg.norm(w) < .012
                 and np.linalg.norm(a) < .009 and np.linalg.norm(alpha) < .05)
        if not quiet:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = stamp
        elif stamp-self.quiet_since >= .22 and self.anchor is None:
            self.anchor = (p.copy(), n.copy())
        if self.anchor is not None:
            base, direction = self.anchor
            if (np.linalg.norm(p-base) > .001 or np.linalg.norm(n-direction) > .006
                    or np.linalg.norm(v) > .004 or np.linalg.norm(w) > .025):
                self.anchor = self.quiet_since = None
            else:
                p, n = self.anchor
                for rate in (v, a, w, alpha):
                    rate.fill(0.)
        return p, v, a, n, w, alpha
