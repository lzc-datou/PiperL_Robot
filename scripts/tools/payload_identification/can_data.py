"""Receive-only PiPER-L payload measurements, live or from one candump log."""

import math
from pathlib import Path
import socket
import struct
import time


STATUS = 0x2A1
ANGLES = (0x2A5, 0x2A6, 0x2A7)
MOTORS = tuple(range(0x251, 0x257))
DRIVES = tuple(range(0x261, 0x267))
MEASUREMENTS = ANGLES + MOTORS
FEEDBACK = (STATUS,) + MEASUREMENTS + DRIVES
CAN_FRAME = struct.Struct('=IB3x8s')
SYNC_S = 0.006
GAP_S = 0.030
STATUS_AGE_S = 0.100
DRIVE_AGE_S = 0.200


def candump(path):
    """Read standard (Unix time) interface ID#payload lines without mixing buses."""
    channel = None
    with Path(path).open(encoding='utf-8') as source:
        for number, line in enumerate(source, 1):
            if not line.strip() or line.lstrip().startswith('#'):
                continue
            try:
                stamp, interface, data = line.split()
                if not stamp.startswith('(') or not stamp.endswith(')'):
                    raise ValueError('timestamp')
                stamp = float(stamp[1:-1])
                raw_id, payload = data.split('#', 1)
                if len(raw_id) != 3 or int(raw_id, 16) not in FEEDBACK:
                    continue
                identifier = int(raw_id, 16)
                payload = bytes.fromhex(payload)
                if len(payload) != 8:
                    raise ValueError('DLC')
            except ValueError as exc:
                raise ValueError(f'{path}:{number} 无效的 candump 反馈') from exc
            if channel is not None and interface != channel:
                raise ValueError(f'{path}:{number} 包含多个 CAN 端口，请先按端口分开')
            channel = interface
            yield stamp, identifier, payload


def live(channel):
    """Yield kernel receive times in Unix seconds, never a command or an SDK call."""
    if not channel:
        raise ValueError('需要明确指定一个 CAN 端口')
    # Linux 64-bit Python builds may not expose SO_TIMESTAMPNS (native timespec).
    timespec = struct.Struct('@ll')
    if timespec.size != 16:
        raise RuntimeError('实时采集需要 64 位 Linux 时间戳支持')
    timestamp_ns = getattr(socket, 'SO_TIMESTAMPNS', 35)
    mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_SFF_MASK
    filters = b''.join(struct.pack('=II', i, mask) for i in FEEDBACK)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as receiver:
        receiver.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        receiver.setsockopt(socket.SOL_SOCKET, timestamp_ns, 1)
        receiver.settimeout(0.1)
        receiver.bind((channel,))
        while True:
            try:
                frame, info, _, _ = receiver.recvmsg(CAN_FRAME.size, socket.CMSG_SPACE(timespec.size))
            except socket.timeout:
                yield time.time(), None, None
                continue
            if len(frame) != CAN_FRAME.size:
                continue
            identifier, length, data = CAN_FRAME.unpack(frame)
            if identifier not in FEEDBACK or length != 8:
                continue
            timestamp = next(
                (v for level, kind, v in info if level == socket.SOL_SOCKET and kind == timestamp_ns),
                None,
            )
            if timestamp is None or len(timestamp) < timespec.size:
                raise RuntimeError('未收到内核 CAN 时间戳')
            sec, nsec = timespec.unpack_from(timestamp)
            stamp = sec + nsec * 1e-9
            now = time.time()
            if not -0.001 <= now - stamp <= STATUS_AGE_S:
                yield now, None, None
                continue
            yield stamp, identifier, data


def _fault(identifier, data):
    if identifier == STATUS:
        if (
            data[0] != 1
            or data[1] != 0
            or data[2] not in (0, 1, 2, 3, 5, 6)
            or data[3] not in (0, 2, 6)
            or data[4] not in (0, 1)
            or data[6]
            or data[7]
        ):
            return f'控制器状态异常 0x2A1 {data.hex()}'
    elif identifier in DRIVES and data[5] != 0x40:
        return f'J{identifier-0x260} 未使能或驱动异常 0x{data[5]:02X}'
    return ''


def _invalid(stamp, reason, mode=-1):
    return dict(t=stamp, q=[], current=[], speed=[], mode=mode, valid=False, reason=reason)


def frames_to_samples(frames):
    """Consume each complete set once. Invalid markers interrupt any stationary window.

    Only controller and enable information is cached across samples. Identical
    values with new timestamps are normal when holding still.
    """
    health, pending = {}, {}
    last = window_start = None
    seen = set()
    for stamp, identifier, data in frames:
        if identifier is not None and identifier not in FEEDBACK:
            continue
        if (
            not math.isfinite(stamp)
            or stamp < 0
            or (last is not None and stamp < last)
            or (last == stamp and identifier in seen)
        ):
            # Keep the high-water mark so a replayed block cannot be counted twice.
            yield _invalid(last or 0.0, '反馈时间戳无效、倒退或重复')
            health.clear()
            pending.clear()
            window_start = None
            continue
        if stamp != last:
            seen.clear()
        if identifier is None or (last is not None and stamp - last > GAP_S):
            yield _invalid(stamp, 'CAN 反馈中断或过期')
            health.clear()
            pending.clear()
            window_start = None
        last = stamp
        if identifier is None:
            continue
        seen.add(identifier)
        if window_start is None:
            window_start = stamp
        elif stamp - window_start > GAP_S:
            missing = ','.join(f'0x{k:03X}' for k in MEASUREMENTS if k not in pending)
            yield _invalid(stamp, f'六轴测量组中断，缺少 {missing}')
            pending.clear()
            window_start = stamp
        if len(data) != 8:
            health.clear()
            pending.clear()
            yield _invalid(stamp, '反馈长度异常')
            continue
        if identifier not in MEASUREMENTS:
            reason = _fault(identifier, data)
            previous = health.get(STATUS)
            if identifier == STATUS and previous and previous[1][2] != data[2] and not reason:
                reason = '运动模式变化'
            if reason:
                pending.clear()
                window_start = None
                yield _invalid(stamp, reason, data[2] if identifier == STATUS else -1)
            health[identifier] = stamp, data
            continue

        pending[identifier] = stamp, data
        if len(pending) != len(MEASUREMENTS):
            continue
        if stamp - min(t for t, _ in pending.values()) > SYNC_S:
            yield _invalid(stamp, '角度和电机反馈不同步')
            pending.clear()
            window_start = None
            continue
        window_start = stamp
        for key in (STATUS,) + DRIVES:
            age = STATUS_AGE_S if key == STATUS else DRIVE_AGE_S
            if key not in health or stamp - health[key][0] > age:
                reason = f'反馈 0x{key:03X} 缺失或过期'
                break
            reason = _fault(key, health[key][1])
            if reason:
                break
        if reason:
            yield _invalid(stamp, reason)
        else:
            q = [
                math.radians(value * 0.001)
                for key in ANGLES
                for value in struct.unpack('>ii', pending[key][1])
            ]
            motors = [struct.unpack_from('>hh', pending[key][1]) for key in MOTORS]
            yield dict(
                t=stamp,
                q=q,
                current=[v[1] * 0.001 for v in motors],
                speed=[v[0] * 0.001 for v in motors],
                mode=health[STATUS][1][2],
                valid=True,
                reason='',
            )
        pending.clear()
