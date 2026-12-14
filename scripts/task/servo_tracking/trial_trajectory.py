"""Base-frame, translation-only reference used by the explicit visual bench mode."""
from math import sin, tau

PROFILES = {'low': (.030, .25), 'medium': (.030, .50), 'high': (.020, .80)}


def offset(profile, elapsed):
    amplitude, frequency = PROFILES[profile]
    if not 0 <= elapsed < 6 / frequency:
        return 0.
    return amplitude * sin(tau * frequency * elapsed)


FREEHAND = ('freehand150', 'freehand180')


class FreehandTrace:
    """Replay the recorded base-Y reference relative to the starting TCP."""
    def __init__(self, directory):
        import hashlib
        import json
        import numpy as np
        from pathlib import Path

        path = Path(directory) / 'tracking.jsonl'
        data = path.read_bytes()
        self.digest = hashlib.sha256(data).hexdigest()
        samples = [r for line in data.splitlines() if (r := json.loads(line)).get('event') == 'tracking_sample']
        if not samples or len({(r['generation'], r['target_id']) for r in samples}) != 1:
            raise ValueError('回放要求单一目标的连续记录')
        self.times = np.array([r['stamp'] for r in samples])
        self.times -= self.times[0]
        self.positions = np.array([r['target_m'][1] for r in samples])
        self.positions -= self.positions[0]
        if (not np.isfinite(self.times).all() or not np.isfinite(self.positions).all()
                or np.any(np.diff(self.times) <= 0) or self.times[-1] < 41):
            raise ValueError('回放时间或目标坐标无效，要求至少 41 秒')
        self.duration = float(self.times[-1])

    def offset(self, elapsed):
        import numpy as np
        return np.interp(elapsed, self.times, self.positions)
