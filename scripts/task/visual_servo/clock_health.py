"""Local clock evidence only. Never repair timestamps or extend motion leases."""
import json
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
    """Compare two timestamps on each journal entry, within the same boot."""
    previous = step = None
    for record in sorted(records, key=lambda item: int(item['__MONOTONIC_TIMESTAMP'])):
        mono = int(record['__MONOTONIC_TIMESTAMP']) / 1e6
        offset = int(record['__REALTIME_TIMESTAMP']) / 1e6 - mono
        if previous is not None and 0 <= now-mono <= 1800 and abs(offset-previous) >= .1:
            step = offset-previous
        previous = offset
    return step


def preflight():
    # Only at launch, never in a ROS callback. systemd-resolved observes steps
    # even when the time synchronisation service does not log its correction.
    try:
        result = subprocess.run(
            ['journalctl', '-b', '-u', 'systemd-resolved', '--grep=Clock change detected',
             '-n', '16', '--no-pager', '-o', 'json'], capture_output=True, text=True, timeout=3)
        if result.returncode:
            return '未取得本次开机的时钟变化记录，请核对系统校时状态'
        step = recent_step(map(json.loads, result.stdout.splitlines()), time.monotonic())
    except (OSError, subprocess.TimeoutExpired, ValueError, TypeError, KeyError):
        return '无法读取时钟历史，请核对系统校时状态'
    if step is not None:
        raise ValueError(f'近 30 分钟检测到系统时间跳变 {step*1000:+.1f} ms，'
                         '可能触发反馈超时和阻尼急停，拒绝启动实机视觉伺服。请先排查系统校时。')
    return ''


def exposure_monotonic(stamp, received, ros_now, mono_now, original=None):
    """Map an already validated exposure conservatively. Never extend an earlier lease."""
    sample = min(received, mono_now-max(0., ros_now-stamp))
    return sample if original is None else min(sample, original)
