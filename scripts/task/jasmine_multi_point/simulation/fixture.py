"""Render static USD geometry at the mock arm's current FK. Truth only used for scoring."""

import time

import numpy as np

from ..camera.rgbd import Stamp
from .camera import CAMERA_ID, Optics
from .render import Renderer, bud_instances, bud_transform, foliage


class Fixture:
    def __init__(self, origin, current, count, empty_first=False, *, wide=False, dense=False):
        self.origin = origin.copy()
        self.current = current
        self.optics = Optics()
        self.renderer = Renderer(self.optics, 16)
        self.objects = foliage(origin, 48)
        self.empty = self.objects.copy() if empty_first else None
        self.serial = 0
        self.truth = []
        self.corollas = []
        layout = [(12, -16, 164), (-15, 18, 165), (14, 19, 167), (-16, -18, 163), (0, 0, 165)]
        if wide:
            # Beyond both former observation limits. Truth is never sent to perception.
            layout = [(15, -50, 220), (15, 50, 225), (55, 50, 225), (55, -50, 220), (55, 0, 220)]
        elif dense:
            # Distinct neighbouring corollas inside the previous 12 mm exclusion radius.
            layout = [(10, -6, 164), (10, 5.5, 164), (-17, -6, 164), (-17, 5.5, 164), (10, 24, 164)]
        for i, xyz in enumerate(layout[:count]):
            tip = np.array(xyz) * 0.001
            self.objects.extend(bud_instances(origin @ bud_transform(tip, [0, 0], i * 30, [1, 1])))
            self.corollas.append(self.objects[-4])
            self.truth.append((origin @ np.r_[tip, 1])[:3])

    def reset(self):
        self.pose = self.current()

    def frame(self):
        self.serial += 1
        rgb, depth = self.renderer.capture(
            self.pose,
            self.empty if self.empty is not None and self.serial <= 12 else self.objects,
            self.serial,
        )
        meta = Stamp('static', CAMERA_ID, self.optics.frame, self.serial, time.time(), self.optics.digest)
        return rgb, depth, meta, self.pose

    def score(self, tcp, view):
        errors = np.array([tcp[:3, :3].T @ (p - tcp[:3, 3]) for p in self.truth])
        i = int(np.argmin(np.linalg.norm(errors[:, :2], axis=1)))
        # Intersect the original observation ray with the underlying noiseless USD mesh.
        # The nominal bud tip is a different point; report both distances.
        mount, mesh = self.corollas[i]
        cam = (self.origin @ self.optics.work_T_color)[:3, 3]
        ray = view.surface - cam
        ray /= np.linalg.norm(ray)
        vertices = mesh.p @ mount[:3, :3].T + mount[:3, 3]
        a, b, c = vertices[mesh.f].transpose(1, 0, 2)
        e, f = b - a, c - a
        h = np.cross(ray, f)
        dot = lambda x, y: np.einsum('ij,ij->i', x, y)
        det = dot(e, h)
        inv = np.divide(1.0, det, out=np.zeros_like(det), where=np.abs(det) > 1e-14)
        s = cam - a
        q = np.cross(s, e)
        u, v, t = inv * dot(s, h), inv * (q @ ray), inv * dot(f, q)
        hits = t[(u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)]
        if not len(hits):
            raise ValueError('采样射线没有命中目标花冠')
        actual = cam + ray * min(hits)
        return dict(
            gap_mm=float(tcp[:3, 2] @ (actual - tcp[:3, 3]) * 1000),
            truth_id=i + 1,
            lateral_mm=float(np.linalg.norm(errors[i, :2]) * 1000),
            tip_gap_mm=float(errors[i, 2] * 1000),
        )
