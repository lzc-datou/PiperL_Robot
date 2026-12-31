"""Recover missing small buds from the previous frame and recent flower detail."""

import cv2
import numpy as np

from .geometry import cover, iou


def _overlap(a, b):
    return iou(np.asarray(a), np.asarray(b), eps=1e-9)


class Bridge:
    """Allow a three-class proposal to bridge a single missed bud detection."""

    def __init__(self):
        self.previous = []

    def step(self, boxes, tri):
        # Update first to prevent recovered boxes from supporting another recovery.
        previous = self.previous
        self.previous = [b for b in boxes if not b[5] and b[4] >= 0.35]
        candidates = np.asarray([b for b in tri if b[5] != 2 and b[4] >= 0.30])
        if not previous or not len(candidates):
            return boxes
        old = np.asarray(previous)
        if boxes:
            candidates = candidates[_overlap(candidates, boxes).max(1) < 0.40]
            old = old[_overlap(old, boxes).max(1) < 0.50]
        if not len(old):
            return boxes
        matches = _overlap(candidates, old)
        extra = []
        for box, row in zip(candidates, matches):
            j = int(row.argmax())
            if row[j] < 0.35:
                continue
            if extra and _overlap([box], extra).max() >= 0.40:
                continue
            matches[:, j] = -1
            extra.append(box[:4].tolist() + [0.25, 0.0])
        return boxes + extra


def refine(boxes):
    """Trim 2.5% from top and bottom of small buds, then suppress duplicates."""
    if not boxes:
        return boxes
    x = np.array(boxes, dtype=float)
    wh = x[:, 2:4] - x[:, :2]
    small = (wh.min(1) < 25) & (x[:, 5] == 0)
    if not small.any():
        return boxes
    delta = wh[small, 1] * 0.025
    x[small, 1] += delta
    x[small, 3] -= delta
    keep = np.ones(len(x), bool)
    above = iou(x, x) > 0.70
    for i in range(len(x)):
        if keep[i]:
            keep[i + 1 :] &= ~above[i, i + 1 :]
    return x[keep].tolist()


def _patches(image, buds, flowers):
    h, w = image.shape[:2]
    for box, overlap in zip(buds, cover(buds, flowers)):
        if overlap < 0.30 or box[4] < 0.35 or min(box[2] - box[0], box[3] - box[1]) > 34:
            continue
        x, y, u, v = map(round, box[:4])
        if x < 3 or y < 3 or u > w - 3 or v > h - 3 or min(u - x, v - y) < 8:
            continue
        yield box, image[y - 2 : v + 2, x - 2 : u + 2].copy()


def _project(image, patches, buds, flowers):
    """Find current locations of recent patches with normalized correlation."""
    for box, patch in patches:
        x, y, u, v = map(round, box[:4])
        x0, y0 = max(0, x - 18), max(0, y - 18)
        window = image[y0 : v + 18, x0 : u + 18]
        scores = cv2.matchTemplate(window, patch, cv2.TM_CCOEFF_NORMED)
        _, score, _, (i, j) = cv2.minMaxLoc(scores)
        if score < 0.68:
            continue
        moved = box[:4] + np.array([x0 + i + 2 - x, y0 + j + 2 - y] * 2)
        if cover(moved[None, :], flowers)[0] < 0.25:
            continue
        if len(buds) and _overlap([moved], buds).max() >= 0.36:
            continue
        yield score, moved


class Seen:
    """Remember four frames of texture near petals. Never store projected boxes."""

    def __init__(self):
        self.past = []

    def step(self, image, boxes, tri):
        flowers = np.asarray(
            [b for b in boxes if b[5] and b[4] >= 0.30]
            + [b for b in tri if b[5] == 2 and b[4] >= 0.36]
        )
        current = [b for b in boxes if not b[5]]
        buds = np.asarray(current)
        previous = self.past
        patches = list(_patches(image, buds, flowers)) if len(flowers) else []
        self.past = [patches] + previous[:3]
        if not len(flowers) or not any(previous):
            return boxes
        support = [b for b in tri if b[5] != 2 and b[4] >= 0.12] + current
        projections = [list(_project(image, group, buds, flowers)) for group in previous]
        extra = []
        for k, group in enumerate(projections):
            for score, box in group:
                if extra and _overlap([box], extra).max() >= 0.34:
                    continue
                linked = [box]
                for others in projections[k + 1 :]:
                    if others:
                        candidates = [b for _, b in others]
                        match = _overlap([box], candidates)[0]
                        if match.max() > 0.52:
                            linked.append(candidates[match.argmax()])
                mean = np.mean(linked, axis=0)
                confirmed = support and _overlap([mean], support).max() >= 0.34
                if (confirmed and (score >= 0.87 or len(linked) > 1)) or (
                    len(linked) >= 2 and score >= 0.86
                ):
                    extra.append(mean.tolist() + [0.25, 0.0])
        return boxes + extra
