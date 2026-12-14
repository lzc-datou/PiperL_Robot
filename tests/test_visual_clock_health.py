from types import SimpleNamespace

import numpy as np
import pytest

from servo_tracking.core import FreshJoints, JOINTS
from scripts.task.visual_servo import clock_health
from scripts.task.visual_servo.backend import VisualBackend


def record(t, offset):
    return {'__MONOTONIC_TIMESTAMP': str(t*1000000),
            '__REALTIME_TIMESTAMP': str(t*1000000+offset)}


def test_dec13_clock_evidence():
    data = [record(1, 1796174455397866), record(2, 1796174455855660)]
    assert clock_health.recent_step(data, 3) == pytest.approx(.457794, abs=1e-6)
    data.append(record(3, 1796174455293285))
    assert clock_health.recent_step(data, 4) == pytest.approx(-.562375, abs=1e-6)
    assert clock_health.recent_step(reversed(data), 4) == pytest.approx(-.562375, abs=1e-6)
    assert clock_health.recent_step(data, 1900) is None
    assert clock_health.recent_step([record(1, 0), record(2, 100)], 3) is None


@pytest.mark.parametrize('elapsed,wall', [(.008, 100.465794), (.008, 99.445625), (.3, 100.3)])
def test_never_refresh_stale_feedback(elapsed, wall):
    feedback = FreshJoints()
    feedback.update(JOINTS, np.zeros(6), 100., now=10.)
    with pytest.raises(ValueError, match='接收间隔=.*源时间年龄='):
        feedback.get(.25, now=10.+elapsed, wall=wall)
    assert feedback.received == 10.


def test_idle_step_latches_until_restart(monkeypatch):
    b = SimpleNamespace(mode='real', guard_info={}, clock_baseline=20., source_ok=False, input_reason='')
    monkeypatch.setattr('scripts.task.visual_servo.backend.clock_offset', lambda: 20.457794)
    assert '系统时间跳变' in VisualBackend.start_issue(b)
    monkeypatch.setattr('scripts.task.visual_servo.backend.clock_offset', lambda: 20.)
    assert '系统时间跳变' in VisualBackend.start_issue(b)
    b.mode = 'sim'
    assert '系统时间跳变' not in VisualBackend.start_issue(b)
