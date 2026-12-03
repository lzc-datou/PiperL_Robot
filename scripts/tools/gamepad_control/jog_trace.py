"""Short event windows for reconstructing joystick, command and feedback timing."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np


def _json_number(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f'Unsupported trace value: {type(value).__name__}')


class JogTrace:
    def __init__(self, directory, rate, warn):
        self.directory = Path(directory)
        self.history = deque(maxlen=int(3.5 * rate) + 2)
        self.events = []
        self.last_limit_event = None
        self.number = 0
        self.warn = warn
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='gamepad_trace')

    def trigger(self, now, reason, details=None):
        if reason == '点动方向受限':
            previous = self.last_limit_event
            self.last_limit_event = now, details
            if previous and now - previous[0] <= 1. and previous[1] == details:
                return
        else:
            self.last_limit_event = None
        self.events.append(dict(monotonic_s=now, reason=reason, details=details))

    def sample(self, now, values):
        self.history.append(values)
        if self.events and now >= self.events[0]['monotonic_s'] + 1.:
            self.flush(now)

    def flush(self, now):
        if not self.events:
            return
        first = self.events[0]['monotonic_s']
        due = [e for e in self.events if e['monotonic_s'] + 1. <= now]
        if not due:
            return
        end = due[-1]['monotonic_s'] + 1.
        samples = [s for s in self.history if first-2. <= s['monotonic_s'] <= end]
        self.events = self.events[len(due):]
        self.number += 1
        self.writer.submit(self._write, self.number, due, samples)

    def _write(self, number, events, samples):
        path = self.directory / f'jog_event_{number:04d}.json'
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            part = path.with_suffix('.tmp')
            part.write_text(json.dumps(dict(events=events, samples=samples), ensure_ascii=False,
                                       allow_nan=False, default=_json_number), encoding='utf-8')
            part.replace(path)
        except (OSError, ValueError, TypeError) as exc:
            self.warn(f'手柄诊断记录写入失败 {path} · {exc}')


    def close(self):
        self.flush(float('inf'))
        self.writer.shutdown(wait=True)
