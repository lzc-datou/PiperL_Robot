"""Wall-clock accounting for the driver-free 200 Hz experiments."""
from collections import defaultdict
import os
import time

import numpy as np

from .executor import DT


def wait_until(release):
    delay = release-time.monotonic()
    if delay > .00015:
        time.sleep(delay-.00015)
    while time.monotonic() < release:
        pass


def stats(samples):
    values = np.asarray(samples)
    late = values > 1000.*DT
    edges = np.flatnonzero(np.diff(np.r_[False, late, False]))
    return dict(ms_p50_p99_max=np.percentile(values, [50, 99, 100]).tolist(),
                over_5ms=int(late.sum()), longest_overrun=int((edges[1::2]-edges[::2]).max(initial=0)))


class CycleTiming:
    """One record per tick. Include wake-up jitter only for paced trials."""

    def __init__(self):
        self.samples = defaultdict(list)
        self.affinity = None

    def bind(self, cpu):
        """Optionally pin only this thread after RViz and the probe have started."""
        if cpu is not None:
            allowed = os.sched_getaffinity(0)
            if cpu not in allowed:
                raise ValueError(f'控制线程 CPU {cpu} 不可用，可选 {sorted(allowed)}')
            os.sched_setaffinity(0, {cpu})
            self.affinity = allowed

    def restore(self):
        if self.affinity is not None:
            os.sched_setaffinity(0, self.affinity)
            self.affinity = None

    def start(self, release=None):
        self.release = release
        self.begin = self.last = time.monotonic()
        self.cpu = time.thread_time()

    def mark(self, name):
        now = time.monotonic()
        self.samples[name].append((now-self.last)*1000.)
        self.last = now

    def finish(self):
        cpu = time.thread_time()-self.cpu
        now = time.monotonic()
        self.samples['cycle'].append((now-self.begin)*1000.)
        self.samples['cpu'].append(cpu*1000.)
        if self.release is not None:
            self.samples['wake'].append((self.begin-self.release)*1000.)
            self.samples['response'].append((now-self.release)*1000.)

    def summary(self):
        data = {name: stats(values) for name, values in self.samples.items() if values}
        if 'wake' in data:
            data['wake']['late_starts_by_full_period'] = int(np.count_nonzero(np.asarray(self.samples['wake']) >= 1000.*DT))
        return data

    def report(self):
        for name in ('cycle', 'response'):
            if name in self.samples:
                data = stats(self.samples[name])
                median, p99, peak = data['ms_p50_p99_max']
                label = '完整计算' if name == 'cycle' else '含唤醒延迟'
                print(f"{label} P50/P99/最大 {median:.3f}/{p99:.3f}/{peak:.3f} ms，"
                      f"超过 5 ms 共 {data['over_5ms']}/{len(self.samples[name])} 拍，"
                      f"最长连续 {data['longest_overrun']} 拍", flush=True)
