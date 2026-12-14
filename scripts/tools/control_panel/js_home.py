"""Use pyAgxArm.move_js with the control panel's cancellable SocketCAN writer."""
import math
import struct

from .core import CanFeedback

# Validate the SDK output before handing any part of a group to the writer.
JS_SPEED_PERCENT = 10
JS_SPEED_FRAME = bytes((1, 0xFF, JS_SPEED_PERCENT, 0, 0, 0, 0, 0))
JS_MODE = bytes((1, 1, JS_SPEED_PERCENT, 0xAD, 0, 0, 0, 0))
PAIR_IDS = (0x155, 0x156, 0x157)


class _FrameBuffer:
    """SDK communication sink. No connection, thread or second physical writer."""
    def __init__(self):
        self.frames = []

    def get_channel(self):
        return 'panel-buffer'

    def send(self, message):
        if (message.is_extended_id or message.is_remote_frame or message.is_error_frame
                or message.is_fd or message.dlc != 8 or len(message.data) != 8):
            raise RuntimeError('move_js 返回了非标准 CAN 数据帧')
        self.frames.append((message.arbitration_id, bytes(message.data)))


class MoveJS:
    """One SDK instance per home, retaining its own 0x151 duplicate throttle."""
    def __init__(self, channel):
        from pyAgxArm import PiperFW
        from scripts.task.common.piper_l import create_piper_l

        # V189 inherits this same V188 JS implementation. No SDK connect/enable.
        self.profile = PiperFW.V188
        self.arm = create_piper_l(firmware_profile=self.profile, channel=channel)
        self.context = self.arm.get_context()
        if self.context.get_comm() is not None:
            raise RuntimeError('move_js 驱动已占用通信接口，拒绝双通道发送')
        self.first_sent = None
        self.confirmed = False
        self.echoes = {}

    def encode(self, target, limits):
        if len(target) != 6 or len(limits) != 6:
            raise ValueError('move_js 需要六个关节角')
        for j, (q, (low, high)) in enumerate(zip(target, limits), 1):
            if not math.isfinite(q) or not low <= q <= high:
                raise ValueError(f'move_js J{j} 参考越界')
        # Pass actual radian targets to the official driver, including its
        # JS mode selection, protocol codec and duplicate-frame suppression.
        buffer = _FrameBuffer()
        self.context.comm = buffer
        try:
            self.arm.set_speed_percent(JS_SPEED_PERCENT)
            self.arm.move_js(list(target))
        finally:
            self.context.comm = None

        batch = buffer.frames
        if batch[:2] != [(0x151, JS_SPEED_FRAME), (0x151, JS_MODE)]:
            raise RuntimeError('move_js 速度设置或 JS 模式帧异常，未发送')
        pairs = batch[2:]
        if tuple(key for key, _ in pairs) != PAIR_IDS:
            raise RuntimeError('move_js 目标组缺失、乱序或模式异常')
        angles = [v for _, data in pairs for v in struct.unpack('>ii', data)]
        for j, (v, q, (low, high)) in enumerate(zip(angles, target, limits), 1):
            if v != round(math.degrees(q)*1000) or not low <= math.radians(v/1000) <= high:
                raise RuntimeError(f'move_js J{j} 编码与目标不符或量化后超限')
        # Both speed and JS mode use 0x151. Preserve their order for loopback.
        self.echoes = {}
        for key, payload in batch:
            self.echoes.setdefault(key, []).append(payload)
        return batch

    def observe(self, state, frame, now, timeout):
        # 0x2A1 omits the MIT flag. Require an observed MIT -> J transition
        # after our JS command, and reject conflicting commands on this port.
        if frame and frame[0] in CanFeedback.CONTROL_IDS:
            key, payload = frame
            expected = self.echoes.get(key)
            if not expected or expected.pop(0) != payload:
                raise RuntimeError(f'JS 回零检测到冲突控制帧 0x{key:03X}')
        if not self.confirmed and now - self.first_sent >= timeout:
            raise RuntimeError('JS 回零模式反馈超时，未确认 0x01')
        if state.motion_ready(1):
            self.confirmed = True
        elif self.confirmed or not state.mit_ready():
            raise RuntimeError('JS 回零模式异常，'+state.explain())
