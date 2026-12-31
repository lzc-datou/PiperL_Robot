"""Causal Steady recognition and tracking. Use a fresh instance for each clip."""

from functools import partial

import cv2
import numpy as np

from .history import History, quality
from .recovery import Bridge, Seen, refine


def balance(image, soft=False):
    """Estimate blue cast on a sparse grid and correct the BGR channels."""
    b, g, r = image[5::12, 5::12].mean((0, 1))
    if r >= 0.925 * g or b < g * 0.97:
        return image, 1.0
    gain = np.array(
        [
            max(0.85, min(1.0, 0.99 * g / b)),
            1.0,
            min(1.92, 0.98 * g / max(r, 1)),
        ]
    ) ** (0.70 if soft else 1.0)
    table = np.rint(np.arange(256)[:, None] * gain).clip(0, 255)
    return cv2.LUT(image, table.astype(np.uint8).reshape(256, 1, 3)), float(gain[2])


class ColorVotes:
    """Confirm sustained agreement between two color corrections on the same ID."""

    def __init__(self):
        self.memory = {}

    @staticmethod
    def _promotion(box, j, result):
        # Only reconsider green buds with a reliable crop and no strong green anchor.
        anchor = result["anchors"][j]
        if (
            not result["verified"]
            or result["cls"][j] != 1
            or box[4] < 0.45
            or result["quality"][j] < 0.55
            or (anchor and anchor[1] == 1 and anchor[0] >= 0.85)
        ):
            return None
        first, second = (view[j] for view in result["verified"])
        if min(first, second) > 0.60 and abs(first - second) < 0.07:
            return (first + second) * 0.5
        return None

    def step(self, frame_index, boxes, ids, result):
        current = {}
        for j, (box, tid) in enumerate(zip(boxes, ids)):
            if not tid or box[5]:
                continue
            previous, last = self.memory.get(tid, ([], None))
            flags = [(f, v) for f, v in previous if frame_index - f < 8]
            promotion = self._promotion(box, j, result)
            if promotion is not None:
                flags.append((frame_index, promotion))
                if len(flags) >= 4:
                    last = (frame_index, sum(v for _, v in flags) / len(flags))
            if last and frame_index - last[0] <= 8:
                if result["verified"] and min(view[j] for view in result["verified"]) < 0.30:
                    last, flags = None, []
                elif box[4] >= 0.30:
                    result["sm"][j] = max(result["sm"][j], last[1])
                    result["cls"][j] = 0
            current[tid] = (flags, last)
        self.memory = current


class Steady:
    """Run a single clip. All weights and the selected fold belong to the engine."""

    def __init__(self, engine):
        self.engine = engine
        self.bridge = Bridge()
        self.seen = Seen()
        self.history = History()
        self.alternates = None
        self.votes = ColorVotes()
        self.engine.start()

    def step(self, frame_index, im):
        if im.shape != (720, 1280, 3) or im.dtype != np.uint8:
            raise ValueError("Steady 需要 1280×720 的 BGR 彩色帧，像素类型为 uint8。")
        from .engine import unpack

        corrected, gain = balance(im)
        pred, motion = self.engine.proposals(im)
        boxes, tri = unpack(pred)
        boxes = refine(self.bridge.step(boxes, tri))
        real = len(boxes)
        boxes = self.seen.step(im, boxes, tri)
        ids = self.engine.associate(im, boxes, motion)
        if len(ids) != len(boxes) or len(set(ids) - {0}) != sum(tid > 0 for tid in ids):
            raise ValueError("BoT-SORT 返回了重复的跟踪编号或框数不符。")
        q = quality(im, boxes)

        result = self.history.step(
            frame_index, boxes, ids, tri, partial(self.engine.classify, im), q
        )
        result["verified"] = []
        if gain > 1.001:
            if self.alternates is None:
                self.alternates = (History(), History())
            moderate, _ = balance(im, soft=True)
            for history, view in zip(self.alternates, (moderate, corrected)):
                scores = history.scores(
                    frame_index, boxes, ids, result["anchors"], partial(self.engine.classify, view), q
                )
                result["verified"].append(scores)
        else:
            self.alternates = None

        reported = result["reported"]
        for i in range(real, len(boxes)):
            if i not in reported and result["sm"][i] > 0.65:
                reported.append(i)
        self.votes.step(frame_index, boxes, ids, result)
        reported.sort()
        pick = max(
            (i for i in reported if result["cls"][i] == 0),
            key=lambda i: result["sm"][i] * boxes[i][4] * (0.85 + 0.15 * q[i]),
            default=None,
        )
        return dict(p=boxes, ids=ids, sm=result["sm"], cls=result["cls"], reported=reported, pick=pick)
