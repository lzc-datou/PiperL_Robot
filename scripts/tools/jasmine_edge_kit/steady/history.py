"""Maturity estimates from fresh observations of continuously tracked buds."""

from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

from .geometry import iou


def quality(image, boxes):
    """Score each crop by sharpness, size, confidence, crowding and exposure."""
    if not boxes:
        return []
    bb = np.asarray(boxes, dtype=np.float32)
    a, b = bb[:, :2], bb[:, 2:4]
    size = (b - a).clip(0.01)
    cross = (np.minimum(b[:, None], b) - np.maximum(a[:, None], a)).clip(0).prod(2)
    np.fill_diagonal(cross, 0)
    crowd = (cross.max(1) / size.prod(1)).clip(0, 1)
    crops = np.zeros((len(boxes), 16, 16), np.uint8)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    for j, (x1, y1, x2, y2, _, cls) in enumerate(boxes):
        if cls:
            continue
        x, y = int(x1), int(y1)
        tile = gray[y : max(y + 1, int(y2 + 0.5)), x : max(x + 1, int(x2 + 0.5))]
        if tile.size:
            cv2.resize(tile, (16, 16), dst=crops[j], interpolation=cv2.INTER_LINEAR)
    v = crops.astype(np.float32)
    lap = 4 * v[:, 1:-1, 1:-1] - v[:, :-2, 1:-1] - v[:, 2:, 1:-1] - v[:, 1:-1, :-2] - v[:, 1:-1, 2:]
    sharp = (np.mean(np.minimum(abs(lap), 60), axis=(1, 2)) / 11).clip(0, 1)
    middle = v[:, 3:13, 3:13]
    clip = ((middle < 16) | (middle > 248)).mean((1, 2))
    scale = (size.min(1) / 32).clip(0, 1)
    score = (
        (0.12 + 0.32 * sharp + 0.27 * bb[:, 4] + 0.16 * scale + 0.13 * (1 - clip))
        * (1 - 0.55 * crowd)
        * (0.45 + 0.55 * (1 - clip))
    )
    return score.round(5).tolist()


def _anchors(boxes, tri):
    """Match each three-class detection to at most one bud."""
    anchors = [None] * len(boxes)
    tri = [b for b in tri if b[4] >= 0.25 and b[5] != 2]
    if boxes and tri:
        matches = iou(np.asarray(boxes), np.asarray(tri))
        for j, box in enumerate(boxes):
            if box[5]:
                continue
            k = int(matches[j].argmax())
            if matches[j, k] >= 0.55:
                anchors[j] = tri[k][4:]
                matches[:, k] = -1
    return anchors


def _dedup(boxes, ids, reported):
    """Drop an unmatched bud if a stronger reported bud already covers it."""
    if not reported:
        return reported
    x = np.asarray(boxes, dtype=float)[reported]
    uncertain = (np.asarray(ids)[reported] == 0) & (x[:, 5] == 0)
    if not uncertain.any():
        return reported
    dup = (iou(x, x) > 0.45) & (x[None, :, 5] == 0)
    keep = np.ones(len(x), bool)
    for i in np.flatnonzero(uncertain):
        keep[i] = not np.any(dup[i, :i] & keep[:i])
    return [i for i, valid in zip(reported, keep) if valid]


def _area(box):
    return (box[2] - box[0]) * (box[3] - box[1])


def _vote(classification, anchor):
    score, color, revised = classification
    # A sufficiently confident green anchor vetoes a hue-based promotion.
    blocked = color >= 0.75 and anchor and anchor[1] == 1 and anchor[0] > 0.50
    if revised is not None and not blocked:
        score = revised
    if anchor:
        weight = 0.35 * anchor[0]
        score = score * (1 - weight) + weight * (1 - anchor[1])
    return score


@dataclass
class _Track:
    # Each crop contributes exactly once, even when classification is skipped.
    # Entries contain frame index, maturity score, area and image quality.
    votes: deque = field(default_factory=deque)
    previous: float | None = None

    def needs_crop(self, frame, box, anchor):
        while self.votes and self.votes[0][0] <= frame - 15:
            self.votes.popleft()
        if len(self.votes) < 3 or frame - self.votes[-1][0] >= 4:
            return True
        recent = [v[1] for v in list(self.votes)[-3:]]
        ripe, green = min(recent) > 0.75, max(recent) < 0.25
        conflict = (
            anchor
            and anchor[0] >= 0.4
            and ((anchor[1] == 0 and green) or (anchor[1] == 1 and ripe))
        )
        return not (
            (ripe or green)
            and not conflict
            and 0.63 < _area(box) / self.votes[-1][2] < 1.6
            and box[4] >= 0.32
        )

    def estimate(self, tracked):
        mean = sum(v[1] for v in self.votes) / len(self.votes)
        if tracked:
            # Use the five clearest views to correct the uniform moving average.
            top = sorted(((q, i, z) for i, z, _, q in self.votes), reverse=True)[:5]
            weights = [max(0.04, q) ** 2 for q, _, _ in top]
            weighted = sum(w * z for w, (_, _, z) in zip(weights, top)) / sum(weights)
            mean = 0.75 * mean + 0.25 * weighted
        prior = 0.52
        score = mean * (1 - prior) / (mean * (1 - prior) + (1 - mean) * prior)
        gap = abs(score - 0.5)
        if self.previous is not None:
            if gap < 0.16:
                weight = 0.065 + 0.33 * gap / 0.16
                score = weight * score + (1 - weight) * self.previous
            elif gap < 0.25:
                score = 0.52 * score + 0.48 * self.previous
        self.previous = score
        return score


class History:
    def __init__(self):
        self.tracks = {}

    def scores(self, frame, boxes, ids, anchors, classify, quality):
        """Share the same box matches across the original and corrected views."""
        current, states, feed = {}, {}, []
        for j, (box, tid) in enumerate(zip(boxes, ids)):
            if box[5]:
                continue
            track = self.tracks.get(tid) or _Track()
            states[j] = track
            if tid:
                current[tid] = track
            if track.needs_crop(frame, box, anchors[j]):
                feed.append(j)
        # A missed ID discards its history, including stale votes after a gap.
        self.tracks = current
        raw = classify([boxes[j][:4] for j in feed])
        for j, item in zip(feed, raw, strict=True):
            score = _vote(item, anchors[j])
            states[j].votes.append((frame, score, _area(boxes[j]), quality[j]))

        scores = [None] * len(boxes)
        for j, track in states.items():
            scores[j] = track.estimate(ids[j])
        return scores

    def step(self, frame, boxes, ids, tri, classify, quality):
        anchors = _anchors(boxes, tri)
        scores = self.scores(frame, boxes, ids, anchors, classify, quality)
        reported = [
            j for j, box in enumerate(boxes)
            if box[5] or ids[j] or box[4] >= 0.30 or anchors[j] is not None
        ]
        classes = [2 if score is None else int(score <= 0.5) for score in scores]
        return dict(
            sm=scores,
            cls=classes,
            anchors=anchors,
            reported=_dedup(boxes, ids, reported),
            quality=quality,
        )
