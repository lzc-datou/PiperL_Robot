"""Send-only CAN control with interface discovery and cancellable queued work."""
import fcntl
import os
from pathlib import Path
import queue
import threading
import time

from scripts.tools.gamepad_control import panel_link

from .core import (COMMANDS, DEFAULT_HOME_SPEED, CanTransport, activate_interface,
                   home_frames, inspect_interface, list_interfaces, ready)


COMMAND_NAMES = {'enable': '使能', 'reset': '重置', 'stop': '阻尼急停', 'home': '回零'}
PORT_BUSY = '发送失败，CAN 端口已被占用'
# Allow mode selection to take effect after reset. This is a host-side
# timing allowance, not a firmware acknowledgement or a retry interval.
MOVEJ_MODE_DELAY_S = 0.100


def command_message(action, frames, *, demo):
    result = '模拟发送' if demo else '已发送'
    lines = [f'{COMMAND_NAMES[action]}指令{result}']
    lines.extend(f'{identifier:03X}#{payload.hex().upper()}' for identifier, payload in frames)
    return '\n'.join(lines)


class Backend:
    def __init__(self, channel=None, *, demo=False, home_speed=DEFAULT_HOME_SPEED, discover=True):
        self.home_batch = home_frames(home_speed)
        self.channel, self.demo, self.home_speed = channel, demo, home_speed
        self.transport = None
        self.interface_index = None
        self.link_revision = 0
        self.connected = self.busy = False
        self.epoch = 0
        self.busy_epoch = None
        self.panel_session = None
        self.displayed_owner = None
        # Track only commands sent by this panel, separately for each CAN port.
        self.ports_awaiting_reset = set()
        self.ui_seen = 0.
        # A send and a port switch are atomic with respect to each other.
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.cancel = threading.Event()
        self.wake_scan = threading.Event()
        self.events, self.jobs = queue.Queue(), queue.Queue()
        self.interfaces = {}
        self.scanned = False
        self.scan_error = ''
        self.auto_choice = channel is None
        self.threads = [threading.Thread(target=self.work, daemon=True)]
        if discover:
            self.threads.append(threading.Thread(target=self.scan_loop, daemon=True))
        for thread in self.threads:
            thread.start()

    def note(self, text):
        self.events.put(text)

    def invalidate(self):
        self.epoch += 1
        self.cancel.set()
        self.cancel = threading.Event()

    def detach(self):
        self.link_revision += 1
        self.interface_index = None
        self.connected = False
        if self.transport:
            self.transport.close()
            self.transport = None

    def select(self, channel):
        with self.lock:
            if channel == self.channel:
                return
            self.invalidate()
            self.detach()
            self.channel = channel
            self.scanned = False
            self.auto_choice = False
            self.busy = False
            self.busy_epoch = None
            self.note(f'已选择 {channel}，正在检查端口' if channel else '请选择 CAN 端口')
        self.wake_scan.set()

    def refresh_interfaces(self, interfaces, scan_revision=None):
        with self.lock:
            if self.shutdown.is_set():
                return
            # Ignore a scan started before a manual connection / port switch.
            if scan_revision is not None and scan_revision != self.link_revision:
                return
            changed = interfaces != self.interfaces or not self.scanned
            old_status = self.interfaces.get(self.channel)
            first_scan = not self.scanned
            self.interfaces, self.scanned, self.scan_error = interfaces, True, ''
            if self.auto_choice and interfaces:
                if len(interfaces) == 1:
                    self.channel = next(iter(interfaces))
                self.auto_choice = False
            if not self.channel:
                if changed:
                    self.note('请选择 CAN 端口' if interfaces else '未检测到 CAN 端口')
                return
            status = interfaces.get(self.channel)
            selected_changed = first_scan or status != old_status
            index = status[3] if status and len(status) > 3 else None
            if (self.connected and index is not None and self.interface_index is not None
                    and index != self.interface_index):
                self.invalidate()
                self.detach()
            if status is None or not ready(status):
                if self.connected:
                    self.invalidate()
                    self.detach()
                    selected_changed = True
                if selected_changed:
                    if status is None:
                        message = f'{self.channel} 不存在，请选择端口'
                    elif not status[0]:
                        message = f'{self.channel} 未启用'
                    else:
                        message = f'{self.channel} 状态异常：{status[2]} / {status[1]} bps'
                    self.note(message)
                return
            if not self.connected:
                self.attach()
            self.interface_index = index

    def attach(self):
        # Caller holds lock. Merely binding a send-only socket emits no CAN frame.
        transport = None if self.demo else CanTransport(self.channel)
        self.transport, self.connected = transport, True
        self.link_revision += 1
        status = self.interfaces.get(self.channel)
        self.interface_index = status[3] if status and len(status) > 3 else None
        self.note(f'{self.channel} 已连接')

    def scan_loop(self):
        while not self.shutdown.is_set():
            self.wake_scan.clear()
            with self.lock:
                scan_revision = self.link_revision
            try:
                interfaces = ({'can0': (True, 1000000, 'ERROR-ACTIVE'),
                               'can1': (False, 1000000, 'STOPPED')}
                              if self.demo else list_interfaces())
                # Preserve simulated manually activated ports between scans.
                if self.demo:
                    with self.lock:
                        if self.connected and self.channel in interfaces:
                            interfaces[self.channel] = (True, 1000000, 'ERROR-ACTIVE')
                self.refresh_interfaces(interfaces, scan_revision)
            except Exception as exc:
                with self.lock:
                    if self.shutdown.is_set() or scan_revision != self.link_revision:
                        continue
                    if self.connected:
                        self.invalidate()
                        self.detach()
                    message = str(exc)
                    if message != self.scan_error:
                        self.note('端口检查失败：'+message)
                    self.scan_error = message
                    self.scanned = True
            self.wake_scan.wait(1)

    def submit(self, action):
        if action not in ('connect', 'enable', 'reset', 'home'):
            raise ValueError('未知操作')
        with self.lock:
            if self.busy or self.shutdown.is_set():
                return
            if not self.channel:
                self.note('请先选择 CAN 端口')
                return
            if action != 'connect' and not self.connected:
                self.note('请先连接 CAN')
                return
            if action == 'enable' and self.channel in self.ports_awaiting_reset:
                owner = self._current_owner()
                extra = ('退出视觉伺服后，' if (owner or '').startswith('visual:') else
                         '退出手柄控制后，' if owner else '')
                self.note(f'阻尼急停后，请放稳机械臂。\n{extra}先重置，再使能。')
                return
            self.panel_session = None
            self.submitted = time.monotonic()
            if not self.demo and action != 'connect':
                try:
                    with self._lease(self.channel) as lease:
                        try:
                            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        except BlockingIOError:
                            self.panel_session = panel_link.endpoint(lease)
                            if (self.panel_session or '').startswith('visual:') and action != 'enable':
                                self.note('视觉伺服占用 CAN，仅支持协同使能，请先退出视觉任务')
                                return
                            if not self.panel_session or action == 'reset':
                                self.note(PORT_BUSY)
                                return
                    if self.displayed_owner and self.displayed_owner != (self.channel, self.panel_session):
                        self.note('控制端已变化，已取消，请核对回零方式')
                        return
                except (OSError, ValueError) as exc:
                    self.note(f'检查 CAN 锁失败：{exc}')
                    return
            self.busy = True
            self.busy_epoch = self.epoch
            self.jobs.put((action, self.epoch))

    def check_epoch(self, epoch):
        if self.shutdown.is_set() or epoch != self.epoch:
            raise InterruptedError('待发送操作已取消')

    def send_frame(self, identifier, payload, epoch):
        with self.lock:
            self.check_epoch(epoch)
            if not self.connected:
                raise RuntimeError('请先连接 CAN')
            if not self.demo:
                self.transport.send_frame(identifier, payload)

    def send_command(self, action, epoch):
        cancel = self.cancel
        frames = self.home_batch if action == 'home' else [COMMANDS[action]]
        for index, (identifier, payload) in enumerate(frames, 1):
            # Recheck cancellation and the selected port before every frame.
            try:
                self.send_frame(identifier, payload, epoch)
            except InterruptedError:
                raise
            except OSError as exc:
                if action == 'stop':
                    raise
                raise RuntimeError(f'{COMMAND_NAMES[action]}发送失败（第 {index}/{len(frames)} 帧）：{exc}') from exc
            if action == 'home' and index == 1:
                # Wait outside the send lock, only between 0x151 and 0x155.
                # The next send rechecks the epoch even if cancellation races the timeout.
                cancel.wait(MOVEJ_MODE_DELAY_S)
        with self.lock:
            self.check_epoch(epoch)
            if action == 'stop':
                self.ports_awaiting_reset.add(self.channel)
            elif action == 'reset':
                self.ports_awaiting_reset.discard(self.channel)
            self.note(command_message(action, frames, demo=self.demo))

    def emergency_stop(self):
        # Bypass both the work queue and the port lease. Keep the original
        # socket until this one bounded write finishes, even on a port switch.
        with self.lock:
            if self.shutdown.is_set() or not self.connected:
                return
            self.invalidate()
            try:
                self.send_command('stop', self.epoch)
            except Exception as exc:
                self.note(f'阻尼急停发送失败：{exc}')

    @staticmethod
    def _lease(channel, mode='a+b'):
        path = Path('/tmp') / f'piper_can_{os.getuid()}_{channel}.lock'
        return open(path, mode, opener=lambda path, flags: os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600))

    def operate(self, action, epoch):
        with self.lock:
            self.check_epoch(epoch)
            channel, cancel, session = self.channel, self.cancel, self.panel_session
        if action == 'connect':
            if not self.demo:
                activate_interface(channel, cancel)
                if not ready(inspect_interface(channel)):
                    raise RuntimeError('CAN 状态异常，未接入')
            with self.lock:
                self.check_epoch(epoch)
                if not self.connected:
                    self.attach()
            self.wake_scan.set()
            return
        if self.demo:
            self.send_command(action, epoch)
        elif session:
            # Pin the owner at click time. Never fall back to raw CAN after a
            # refusal, lost reply, or an owner exiting during handover.
            if time.monotonic() - self.submitted > panel_link.FRESH:
                raise RuntimeError('面板请求已过期')
            speed = min(self.home_speed, 10)
            owner = '视觉伺服' if session.startswith('visual:') else '手柄'
            self.note(f'请求手柄协同回零 · {speed}% · B 停止' if action == 'home' else f'请求{owner}协同使能')
            def enable_once():
                with self.lock:
                    if self._current_owner() != session:
                        raise RuntimeError('控制端已变化，已取消使能')
                    self.send_frame(*COMMANDS['enable'], epoch)
            try:
                reply = panel_link.exchange(session, action, speed,
                    lambda: cancel.is_set() or time.monotonic() - self.ui_seen > .4,
                    enable_once)
            except OSError as exc:
                raise RuntimeError(f'{owner}协同中断，请检查机械臂状态：{exc}') from exc
            with self.lock:
                self.check_epoch(epoch)
                self.note(reply)
        else:
            with self._lease(channel) as lease:
                try:
                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as exc:
                    raise RuntimeError(PORT_BUSY) from exc
                self.send_command(action, epoch)
        if action == 'reset':
            cancel.wait(1.0)  # Debounce only. There is no controller acknowledgement.

    def work(self):
        while not self.shutdown.is_set():
            try:
                action, epoch = self.jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self.operate(action, epoch)
            except InterruptedError:
                pass
            except Exception as exc:
                with self.lock:
                    if epoch == self.epoch and not self.shutdown.is_set():
                        self.note(str(exc))
            finally:
                with self.lock:
                    if self.busy_epoch == epoch:
                        self.busy = False
                        self.busy_epoch = None

    def _current_owner(self):
        if self.connected and not self.demo:
            try:
                with self._lease(self.channel, 'rb') as lease:
                    token = panel_link.endpoint(lease)
                    if token:
                        try:
                            fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
                        except BlockingIOError:
                            return token
            except (ValueError, OSError):
                pass
        return None

    def snapshot(self):
        with self.lock:
            self.ui_seen = time.monotonic()
            owner = self._current_owner()
            self.displayed_owner = (self.channel, owner)
            status = self.interfaces.get(self.channel)
            return dict(connected=self.connected, busy=self.busy, channel=self.channel, coordinated=bool(owner),
                        visual_owner=bool(owner and owner.startswith('visual:')),
                        interfaces=dict(self.interfaces), scanned=self.scanned,
                        can_connect=bool(status and not status[0] and not self.scan_error))

    def close(self):
        with self.lock:
            self.shutdown.set()
            self.invalidate()
            self.detach()
        self.wake_scan.set()
        for thread in self.threads:
            thread.join(timeout=0.3)
