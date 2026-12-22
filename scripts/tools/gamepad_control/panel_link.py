"""Single outstanding local request, scoped to the launcher's CAN lock."""
import math
import os
import secrets
import socket
import stat
import struct
import time

SESSION = 'PIPERL_GAMEPAD_PANEL'
VISUAL_SESSION = 'PIPERL_VISUAL_MOVEJ_PANEL'
FRESH = .30


def check_lease(handle):
    info = os.fstat(handle.fileno())
    if info.st_uid != os.getuid() or not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        raise ValueError('CAN 锁文件无效')


def advertise(handle, *, visual=False):
    check_lease(handle)
    token = ('visual:' if visual else '') + secrets.token_hex(16)
    handle.truncate(0)
    handle.write(token if visual else 'gamepad:' + token)
    handle.flush()
    return token


def endpoint(handle):
    check_lease(handle)
    handle.seek(0)
    marker = handle.read(48)
    for kind in (b'gamepad:', b'visual:'):
        if marker.startswith(kind) and len(marker) == len(kind)+32:
            token = marker[len(kind):].decode('ascii')
            if all(c in '0123456789abcdef' for c in token):
                return ('visual:' if kind == b'visual:' else '') + token
    return None


def address(token):
    return f'\0piperl-{os.getuid()}-{token}'


def check_peer(sock):
    credentials = sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
    if struct.unpack('3i', credentials)[1] != os.getuid():
        raise PermissionError('协同会话用户不匹配')


def exchange(token, action, speed, canceled, enable_once):
    """Only the original panel socket may send the single authorized enable frame."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
        sock.settimeout(.08)
        sock.connect(address(token))
        check_peer(sock)
        start = time.monotonic()
        granted = False
        while not canceled():
            now = time.monotonic()
            if now - start > 120:
                raise TimeoutError('协同请求超时，请检查停止状态')
            verb = 'sent' if granted else action
            sock.send(f'{verb} {speed} {now}'.encode())
            try:
                reply = sock.recv(2048).decode()
            except socket.timeout:
                continue
            if not reply:
                raise ConnectionError('协同连接中断，请检查停止状态')
            if reply.startswith('grant '):
                if (granted or action != 'enable' or canceled() or
                        not 0 <= time.monotonic() - float(reply[6:]) < .10):
                    raise InterruptedError('机械臂使能授权失效')
                granted = True
                enable_once()
            else:
                return reply
        raise InterruptedError('面板请求已取消')


class PanelLink:
    """No blocking reads/writes in the gamepad control loop. No request queue."""
    def __init__(self, token):
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            self.listener.setblocking(False)
            self.listener.bind(address(token))
            self.listener.listen(1)
        except OSError:
            self.listener.close()
            raise
        self.peer = self.action = None

    def close(self):
        self.finish('协同控制端已退出')
        self.listener.close()

    def finish(self, message):
        if self.peer is not None:
            try:
                self.peer.send(message.encode())
            except OSError:
                pass
            self.peer.close()
        self.peer = self.action = None

    def grant_enable(self):
        self.peer.send(f'grant {time.monotonic()}'.encode())

    def poll(self, now):
        try:
            peer, _ = self.listener.accept()
        except BlockingIOError:
            pass
        else:
            peer.setblocking(False)
            try:
                check_peer(peer)
                if self.peer is not None:
                    peer.send('控制端正处理其他请求'.encode())
                else:
                    self.peer, self.seen = peer, now
            except OSError:
                pass
            if peer is not self.peer:
                peer.close()
        if self.peer is None:
            return
        if now - self.seen > FRESH:
            raise TimeoutError('控制面板心跳中断')
        try:
            packet = self.peer.recv(128)
        except BlockingIOError:
            return
        # A client may have disappeared while the first request was queued.
        try:
            if not self.peer.recv(1, socket.MSG_PEEK):
                raise ConnectionError('面板连接已关闭')
        except BlockingIOError:
            pass
        action, speed, stamp = packet.decode().split()
        speed, stamp = int(speed), float(stamp)
        if action == 'sent' and self.action == 'enable':
            if not self.sent_at:
                self.sent_at = time.time()
            action = 'enable'
        if (action not in ('enable', 'home') or not 1 <= speed <= 10 or
                not math.isfinite(stamp) or not 0 <= time.monotonic() - stamp <= FRESH):
            raise ValueError('面板请求无效或已过期')
        self.seen = stamp
        if self.action is None:
            self.sent_at = 0.
            self.action, self.speed, self.started = action, speed, now
            return action
        if (action, speed) != (self.action, self.speed):
            raise ValueError('面板请求发生变化')
