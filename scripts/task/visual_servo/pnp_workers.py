"""Bounded side channels for real-camera PnP. Neither worker publishes poses."""
import json
from queue import Empty, Full, Queue
from threading import Condition, Thread
import time

import numpy as np


class PreviewWorker:
    """One pending exposure. Never repeat an old frame to meet the rate."""

    def __init__(self, render, warn, hz=30.):
        self.render, self.warn = render, warn
        self.period = 1./hz
        self.ready = Condition()
        self.pending = None
        self.closed = False
        self.replaced = self.failed = self.published = 0
        self.thread = Thread(target=self._run, name='pnp-preview', daemon=True)
        self.thread.start()

    def submit(self, frame):
        with self.ready:
            if self.closed:
                return
            self.replaced += int(self.pending is not None)
            self.pending = time.monotonic_ns(), frame
            self.ready.notify()

    def _run(self):
        due = 0.
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.closed or self.pending is not None)
                if self.pending is None:
                    return
                remaining = due-time.monotonic()
                if remaining > 0:
                    self.ready.wait(remaining)
                    continue
                queued, frame = self.pending
                self.pending = None
            now = time.monotonic()
            # Average 30 Hz with half a frame of jitter allowance. A slow
            # detection must not shift every later preview by a full tick.
            due = max(due+self.period, now+self.period*.5)
            try:
                self.render(frame, (time.monotonic_ns()-queued)*1.e-6, self.replaced)
                self.published += 1
            except Exception as exc:
                self.failed += 1
                self.warn(f'PnP 预览失败 {exc}', throttle_duration_sec=5.)

    def close(self):
        with self.ready:
            self.closed = True
            self.ready.notify()
        self.thread.join()


class DiagnosticWriter:
    """Move JSON encoding and disk IO off both ROS and preview callbacks."""

    def __init__(self, directory, capacity=512):
        self.frames = (directory/'pnp_frames.jsonl').open('a', encoding='utf-8')
        self.preview = (directory/'pnp_preview.jsonl').open('a', encoding='utf-8')
        self.timing = (directory/'pnp_timing.jsonl').open('a', encoding='utf-8')
        self.windows = {self.frames: [], self.preview: []}
        self.queue = Queue(capacity)
        self.dropped = self.errors = self.written = 0
        self.error = None
        self.write_ns = 0
        self.thread = Thread(target=self._run, name='pnp-log', daemon=True)
        self.thread.start()

    def enqueue(self, row, *, preview=False):
        try:
            self.queue.put_nowait((self.preview if preview else self.frames, row))
        except Full:
            self.dropped += 1

    def _summarize(self, stream):
        rows = self.windows[stream]
        if not rows:
            return
        values = {}
        for row in rows:
            stages = row.get('stages_ms', {})
            for key in ('age_ms', 'processing_ms', 'exposure_to_result_ms'):
                if key in row:
                    values.setdefault(key, []).append(row[key])
            for key, value in stages.items():
                values.setdefault(key, []).append(value)
        stats = {k: dict(n=len(v), p50=float(np.median(v)), p95=float(np.percentile(v, 95)), peak=max(v))
                 for k, v in values.items()}
        summary = dict(source='frames' if stream is self.frames else 'preview', count=len(rows),
                       first_ns=rows[0]['stamp_ns'], last_ns=rows[-1]['stamp_ns'], ms=stats)
        if stream is self.preview and len(rows) > 1:
            elapsed = rows[-1]['published_mono_ns']-rows[0]['published_mono_ns']
            if elapsed > 0:
                summary['hz'] = (len(rows)-1)*1.e9/elapsed
            summary['replaced_total'] = rows[-1]['replaced']
        rows.clear()
        self.timing.write(json.dumps(summary, allow_nan=False)+'\n')
        self.timing.flush()

    def _run(self):
        deadline = time.monotonic()+.25
        while True:
            try:
                item = self.queue.get(timeout=max(0., deadline-time.monotonic()))
            except Empty:
                item = ()
            if item is None:
                break
            start = time.monotonic_ns()
            try:
                if item:
                    stream, row = item
                    stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
                    self.written += 1
                    self.windows[stream].append(row)
                    if len(self.windows[stream]) >= 150:
                        self._summarize(stream)
                if time.monotonic() >= deadline:
                    deadline = time.monotonic()+.25
                    self.frames.flush()
                    self.preview.flush()
            except (OSError, TypeError, ValueError) as exc:
                self.error = str(exc)
                self.errors += 1
            self.write_ns += time.monotonic_ns()-start

    def close(self):
        self.queue.put(None)
        self.thread.join()
        for stream in self.windows:
            try:
                self._summarize(stream)
            except (OSError, TypeError, ValueError) as exc:
                self.error = str(exc)
                self.errors += 1
        for stream in (self.frames, self.preview, self.timing):
            try:
                stream.close()
            except OSError as exc:
                self.error = str(exc)
                self.errors += 1
