"""Local clock evidence only. Never repair timestamps or extend motion leases."""
import math
import subprocess
import time


def clock_offset():
    # Discard a pair if the process was descheduled between the two reads.
    before = time.monotonic()
    wall = time.time()
    after = time.monotonic()
    if after-before <= .005:
        return wall-(before+after)/2
    return None


def recent_step(records, now):
    """Offline diagnostics only. Compare two timestamps on each journal entry, within the same boot."""
    previous = step = None
    for record in sorted(records, key=lambda item: int(item['__MONOTONIC_TIMESTAMP'])):
        mono = int(record['__MONOTONIC_TIMESTAMP']) / 1e6
        offset = int(record['__REALTIME_TIMESTAMP']) / 1e6 - mono
        if previous is not None and 0 <= now-mono <= 1800 and abs(offset-previous) >= .1:
            step = offset-previous
        previous = offset
    return step


WINDOW_S = 3.0
SAMPLE_S = .05
MAX_GAP_S = .15
MAX_SPAN_S = .05


def startup_offset(baseline=None):
    value = clock_offset()
    if value is None or not math.isfinite(value):
        raise ValueError('本次启动无法可靠采样时钟，请重新检查')
    if baseline is not None and abs(value - baseline) >= MAX_SPAN_S:
        raise ValueError(f'本次启动检测到系统时间跳变 {(value-baseline)*1000:+.1f} ms')
    return value


def _require_sync():
    try:
        result = subprocess.run(
            ['timedatectl', 'show', '--property=NTPSynchronized', '--value'],
            capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise ValueError('无法查询当前时钟同步状态，请检查 timedatectl') from exc
    if result.returncode:
        raise ValueError('当前时钟同步查询失败，' + result.stderr.strip())
    if result.stdout.strip() != 'yes':
        raise ValueError('当前系统时钟未确认同步，请检查 timedatectl status')


def preflight():
    """Use only fresh samples. A failed attempt never seeds another attempt."""
    baseline = startup_offset()
    _require_sync()
    offsets = [baseline]
    start = last = time.monotonic()
    while True:
        offsets.append(startup_offset(baseline))
        now = time.monotonic()
        if not 0 <= now - last <= MAX_GAP_S:
            raise ValueError('本次时钟采样中断，无法确认稳定性')
        if now - start >= WINDOW_S:
            break
        last = now
        time.sleep(SAMPLE_S)
    _require_sync()
    offsets.append(startup_offset(baseline))
    span = max(offsets) - min(offsets)
    if span >= MAX_SPAN_S:
        raise ValueError(f'本次启动时钟偏移波动 {span*1000:.1f} ms')
    return ''


def exposure_monotonic(stamp, received, ros_now, mono_now, original=None):
    """Map an already validated exposure conservatively. Never extend an earlier lease."""
    sample = min(received, mono_now-max(0., ros_now-stamp))
    return sample if original is None else min(sample, original)
