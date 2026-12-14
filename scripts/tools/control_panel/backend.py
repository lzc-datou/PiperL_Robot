"""Send-only CAN control with interface discovery and cancellable queued work."""
import fcntl
import os
from pathlib import Path
import queue
import time
import threading

from .core import (CanTransport, CanFeedback, activate_interface, inspect_interface,
                   list_interfaces, ready, COMMANDS, MIT_MODE_FRAME)
from .recovery import prepare_motion
from .mit_home import DEFAULT_SPEED, run_home, save_report


class Backend:
    def __init__(self, channel=None, *, demo=False, home_speed=DEFAULT_SPEED, home_mode='movej',
                 discover=True, mit_integral=False):
        if home_mode not in ('movej', 'mit', 'trajectory'):
            raise ValueError('未知回零模式')
        if mit_integral and home_mode != 'trajectory':
            raise ValueError('积分补偿仅用于 MIT 连续回零')
        self.mit_integral = mit_integral
        self.home_mode = home_mode
        self.home_label = {'movej': 'MoveJ', 'mit': 'MIT', 'trajectory': 'MIT 伺服'}[home_mode]
        if mit_integral:
            self.home_label = 'MIT 积分伺服'
        if home_mode == 'movej' and home_speed is None:
            home_speed = 10
        if home_speed is not None and (type(home_speed) is not int or not 1 <= home_speed <= 100):
            raise ValueError('回零速度比例必须为 1–100 的整数')
        self.homing_epoch = None
        self.home_requested_at = None
        self.channel, self.demo, self.home_speed = channel, demo, home_speed
        self.transport = None
        self.interface_index = None
        self.link_revision = 0
        self.connected = self.busy = False
        self.epoch = 0
        self.busy_epoch = None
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

    def invalidate(self, *, stopping=False):
        # Stop before releasing the original socket during close or port changes.
        if not stopping and self.homing_epoch == self.epoch and self.transport:
            try:
                self.transport.send_frame(*COMMANDS['stop'])
            except Exception as exc:
                self.note(f'中断回零时急停发送失败：{exc}')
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
                        message = f'{self.channel} 未启用，请点击 CAN 连接'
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
        self.note(('演示 · ' if self.demo else '')+f'{self.channel} 已连接 · 1 Mbps')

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
            self.busy = True
            self.busy_epoch = self.epoch
            if action == 'home':
                self.home_requested_at = time.monotonic()
                self.note(f'{self.home_label} 回零准备，正在确认控制权和使能')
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

    def send(self, command, epoch):
        identifier, payload = COMMANDS[command]
        with self.lock:
            self.send_frame(identifier, payload, epoch)
            self.note(('演示 · ' if self.demo else '')+f'已发送 {identifier:03X}#{payload.hex().upper()}')

    def emergency_stop(self):
        with self.lock:
            if self.shutdown.is_set() or not self.connected:
                return
            homing = self.homing_epoch == self.epoch
            self.invalidate(stopping=True)
            if homing:
                # Do not let close or port selection retire the original socket
                # between cancelling a live home group and sending its stop.
                self._stop(self.epoch)
                return
            epoch = self.epoch
            self.threads = [t for t in self.threads if t.is_alive()]
            thread = threading.Thread(target=self._stop, args=(epoch,), daemon=True)
            self.threads.append(thread)
            thread.start()

    def _stop(self, epoch):
        try:
            self.send('stop', epoch)
        except InterruptedError:
            pass
        except Exception as exc:
            self.note('急停发送失败：'+str(exc))

    def prepare(self, channel, epoch, *, enable, report_data=None):
        if self.demo:
            if enable:
                self.send_frame(*MIT_MODE_FRAME, epoch)
                self.send('enable', epoch)
            return
        self.check_epoch(epoch)
        reader = CanFeedback(channel)
        def report(message):
            with self.lock:
                self.check_epoch(epoch)
                self.note(message)
        try:
            def send(identifier, payload):
                self.send_frame(identifier, payload, epoch)

            def check():
                self.check_epoch(epoch)

            state = prepare_motion(reader, send, check, enable=enable, note=report, home_mode=self.home_mode)
            if not enable:
                with self.lock:
                    check()
                    self.homing_epoch = epoch
                try:
                    run_home(reader, state, send, check, self.home_speed, report,
                             report=report_data, requested_at=self.home_requested_at,
                             home_mode=self.home_mode, mit_integral=self.mit_integral)
                finally:
                    with self.lock:
                        if self.homing_epoch == epoch:
                            self.homing_epoch = None
        finally:
            reader.close()

    def operate(self, action, epoch):
        with self.lock:
            self.check_epoch(epoch)
            channel, cancel = self.channel, self.cancel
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
        elif action == 'reset':
            self.send('reset', epoch)
            # Allow the controller to leave emergency stop before accepting the
            # next click. This wait is cancellable, not a confirmation of reset.
            cancel.wait(1.0)
            with self.lock:
                self.check_epoch(epoch)
                self.note(('演示 · ' if self.demo else '')+'重置指令已发送，请再使能')
        elif action == 'enable':
            self.prepare(channel, epoch, enable=True)
            with self.lock:
                self.check_epoch(epoch)
                self.note(('演示 · ' if self.demo else '')+'MIT 模式和六轴使能已'+('模拟确认' if self.demo else '确认'))
        elif action == 'home':
            if not self.demo:
                data = dict(started_ns=time.time_ns(), channel=channel, speed_percent=self.home_speed,
                            stage='prepare', home_mode=self.home_mode, integral_enabled=self.mit_integral, success=False)
                try:
                    # Use the same per-port lease as the gamepad/servo launcher.
                    # Only homing participates. The stop path never waits for it.
                    with (Path('/tmp')/f'piper_can_{os.getuid()}_{channel}.lock').open('a') as lease:
                        try:
                            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        except BlockingIOError as exc:
                            raise RuntimeError('回零失败，该 CAN 端口仍由运动任务占用') from exc
                        self.prepare(channel, epoch, enable=False, report_data=data)
                        data['success'] = True
                except Exception as exc:
                    data['error'] = str(exc)
                    raise
                finally:
                    try:
                        save_report(data)
                    except OSError as exc:
                        self.note(f'{self.home_label} 回零记录保存失败 {exc}')
            with self.lock:
                self.check_epoch(epoch)
                if self.demo:
                    self.note(f'演示 · {self.home_label} 回零模拟完成')
                else:
                    self.note(f"{self.home_label} 回零已确认到位，用时 {data['settled_s']:.2f} 秒，面板已停止发送")
        else:
            self.send(action, epoch)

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

    def snapshot(self):
        with self.lock:
            status = self.interfaces.get(self.channel)
            return dict(connected=self.connected, busy=self.busy, channel=self.channel,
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
