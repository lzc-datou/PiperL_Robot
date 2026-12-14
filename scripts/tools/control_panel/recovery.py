"""Bounded raw-CAN mode/enable recovery; no automatic reset or joint targets."""
import struct
import time

from .core import CanFeedback, COMMANDS, MIT_MODE_FRAME

RESPONSE_TIMEOUT = 2.0
ENABLE_TIMEOUT = 3.0
RETRY_INTERVAL = 0.1
FRESHNESS = 0.5


class State:
    def __init__(self):
        self.status = None
        self.motors = {}
        self.motor_samples = {}

    def update(self, frame, *, preflight=False):
        if frame is None:
            return
        identifier, payload = frame
        now = time.monotonic()
        if preflight and identifier in CanFeedback.CONTROL_IDS:
            raise RuntimeError(f'回零失败，检测到控制帧 0x{identifier:03X}，无法确认独占，请先退出其他控制程序')
        if identifier == 0x2A1:
            self.status = (payload, now)
        elif 0x251 <= identifier <= 0x256:
            # Optional diagnostics only. These are motor-side measurements,
            # not a substitute for joint feedback or drive enable status.
            velocity, current, position = struct.unpack('>hhi', payload)
            self.motor_samples[identifier - 0x250] = (velocity*.001, current*.001, position*.001, now)
        elif 0x261 <= identifier <= 0x266:
            self.motors[identifier - 0x260] = (payload[5], now)

    def status_data(self):
        if self.status and time.monotonic() - self.status[1] <= FRESHNESS:
            return self.status[0]
        return None

    def motor_data(self, joint):
        entry = self.motors.get(joint)
        return entry[0] if entry and time.monotonic() - entry[1] <= FRESHNESS else None

    def check_fault(self):
        data = self.status_data()
        if data is not None:
            if data[1] == 1:
                raise RuntimeError('控制器仍在急停：支撑机械臂后点击重置，再使能、回零')
            # Brake-not-released may clear during enable. Never move with it set.
            if data[1] not in (0, 6) or data[6] or data[7]:
                raise RuntimeError(f'控制器异常：状态 0x{data[1]:02X}，故障码 {data[6:8].hex().upper()}')
        for joint in range(1, 7):
            flags = self.motor_data(joint)
            if flags is not None and flags & 0xBF:
                raise RuntimeError(f'J{joint} 驱动器异常：状态 0x{flags:02X}')

    def enabled(self):
        return all((self.motor_data(joint) or 0) & 0x40 for joint in range(1, 7))

    def mit_ready(self):
        return self.motion_ready(MIT_MODE_FRAME[1][1])

    def motion_ready(self, mode):
        data = self.status_data()
        return (data is not None and data[:3] == bytes((1, 0, mode))
                and data[3] in (0, 2, 6) and self.enabled())

    def explain(self):
        data = self.status_data()
        if data is None:
            return '未收到有效的机械臂状态反馈（0x2A1）；请检查所选端口和机械臂供电'
        missing = [str(j) for j in range(1, 7) if self.motor_data(j) is None]
        if missing:
            return '缺少 J'+ '/J'.join(missing)+' 的有效使能反馈'
        disabled = [str(j) for j in range(1, 7) if not self.motor_data(j) & 0x40]
        if disabled:
            return 'J'+'/J'.join(disabled)+' 未使能，请先点击机械臂使能'
        return f'模式未就绪：控制模式 {data[0]}，运动模式 {data[2]}，状态 {data[1]}'


def prepare_motion(reader, send, check, *, enable, note, home_mode="mit"):
    """Enable in MIT. MoveJ homing may also start in joint mode.

    Only 0x151 / 0x471 may be repeated, for a bounded duration. There is no
    0x150 reset here: leaving emergency stop remains an explicit user action.
    """
    state = State()
    deadline = time.monotonic() + RESPONSE_TIMEOUT
    # Do not try to enable an arm whose current controller state is unknown.
    while state.status_data() is None or (not enable and any(
            state.motor_data(j) is None for j in range(1, 7))):
        check()
        if time.monotonic() >= deadline:
            raise RuntimeError(state.explain())
        state.update(reader.receive(), preflight=not enable)
        state.check_fault()
    state.check_fault()
    if not enable and not state.enabled():
        raise RuntimeError(state.explain())
    if not enable:
        if not state.mit_ready() and not (home_mode == 'movej' and state.motion_ready(1)):
            raise RuntimeError('模式未就绪，请先确认使能，'+state.explain())
        return state
    note('正在确认 MIT 模式并使能六轴')
    mode = MIT_MODE_FRAME
    expected_mode = mode[1][1]
    check()
    send(*mode)
    # Discard pre-command mode confirmation. Motor observations remain bounded
    # by FRESHNESS; the receiver exists only for this user-triggered operation.
    state.status = None
    deadline = time.monotonic() + ENABLE_TIMEOUT
    next_mode = time.monotonic() + RETRY_INTERVAL
    next_enable = time.monotonic() + RETRY_INTERVAL
    enable_sent = False
    while True:
        check()
        now = time.monotonic()
        if now >= deadline:
            raise RuntimeError('恢复超时：'+state.explain())
        state.update(reader.receive())
        check()
        state.check_fault()
        data = state.status_data()
        mode_ready = data is not None and data[0] == 1 and data[2] == expected_mode
        if enable_sent and state.mit_ready():
            return
        now = time.monotonic()
        if not mode_ready and now >= next_mode:
            send(*mode)
            next_mode = now + RETRY_INTERVAL
        if mode_ready and now >= next_enable:
            send(*COMMANDS['enable'])
            if not enable_sent:
                state.motors.clear()
                state.status = None
                next_mode = now + RETRY_INTERVAL
            enable_sent = True
            next_enable = now + RETRY_INTERVAL
