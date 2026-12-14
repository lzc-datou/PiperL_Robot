"""Nonblocking Qt-thread ROS bridge for gamepad controls and status snapshots."""
import json
from math import isfinite
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String, UInt64
from std_srvs.srv import Trigger
from std_srvs.srv import SetBool
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import GamepadTeachReturn, SelectGamepadControl, SelectGamepadTcp, SelectGamepadFrame, SetGamepadStep
from .core import ControlSelection
from .tcp_profiles import TcpProfile


def _number(value):
    return type(value) in (int, float) and isfinite(value)


def _decode_snapshot(msg):
    """Reject invalid JSON, invalid state types and malformed permission flags."""
    data = json.loads(msg.data)
    if (not isinstance(data, dict) or not isinstance(data.get('state'), str)
            or not data['state'].strip()):
        raise ValueError('missing state')
    for key in ('selection_ready', 'servo_switched', 'stop_confirmed', 'gate_closed'):
        if key in data and type(data[key]) is not bool:
            raise ValueError(key)
    for key in ('stop_generation', 'stop_generation_required', 'input_generation'):
        if key in data and (type(data[key]) is not int or data[key] < 0):
            raise ValueError(key)
    return data


def _validate_status(data):
    # Validate values consumed directly by Qt. Missing feedback is a valid
    # backend status and must still reach the UI to clear the displayed pose.
    for key in ('speed_scale', 'home_hold_progress', 'cartesian_speed_fraction'):
        if key in data and not _number(data[key]):
            raise ValueError(key)
    for key, fields in (
        ('speed_limits', ('linear_m_s', 'angular_rad_s', 'joint_rad_s')),
        ('calibration_return', ('speed_scale',)),
        ('step_settings', ('linear_m', 'angular_rad')),
        ('step', ('length', 'progress')),
        ('measured_tcp_speed', ('linear_m_s', 'angular_rad_s')),
    ):
        if key not in data or (key == 'step' and data[key] is None):
            continue
        value = data[key]
        if not isinstance(value, dict) or not all(_number(value[k]) for k in fields):
            raise ValueError(key)
    for key, flag in (('step_settings', 'enabled'), ('step', 'rotational')):
        if data.get(key) is not None and type(data[key][flag]) is not bool:
            raise ValueError(flag)
    if 'active_tcp' in data and 'builtin_tcps' in data:
        TcpProfile(**data['active_tcp'])
        for tcp in data['builtin_tcps']:
            TcpProfile(**tcp)
    feedback = data.get('feedback')
    if feedback is not None:
        if not isinstance(feedback, dict) or not all(_number(feedback[k]) for k in ('age_s', 'source_stamp')):
            raise ValueError('feedback')
        for key, length in (('xyz_m', 3), ('rpy_rad', 3), ('joints_rad', 6)):
            values = feedback[key]
            if not isinstance(values, list) or len(values) != length or not all(map(_number, values)):
                raise ValueError(key)


class GamepadBridge(Node):
    SERVICES={'start','end','stop','recover','shutdown'}
    PENDING_TIMEOUT_S = 3.0
    def __init__(self):
        super().__init__('gamepad_ui')
        self.pub_ui=self.create_publisher(Float64,'/piper_servo/gamepad/ui_heartbeat',1)
        self.pub_speed=self.create_publisher(Float64,'/piper_servo/gamepad/speed_scale',1)
        self.request_clients={name:self.create_client(Trigger,f'/piper_servo/gamepad/{name}') for name in self.SERVICES}
        self.selection_client=self.create_client(SelectGamepadControl,'/piper_servo/gamepad/select_control')
        self.tcp_client=self.create_client(SelectGamepadTcp,'/piper_servo/gamepad/select_tcp')
        self.axes_client = self.create_client(SetBool, '/piper_servo/gamepad/use_tool_axes')
        self.workframe_client = self.create_client(SelectGamepadFrame, '/piper_servo/gamepad/select_frame')
        self.step_client = self.create_client(SetGamepadStep, '/piper_servo/gamepad/set_step')
        self.teach_client = self.create_client(GamepadTeachReturn, '/piper_servo/gamepad/teach_return')
        self.teach_lease = self.create_publisher(UInt64, '/piper_servo/gamepad/calibration_return_heartbeat', 1)
        self.real_gate=self.create_client(SetBool,'/piper_servo/control_enable')
        self.real_hold=self.create_client(Trigger,'/piper_servo/hold_position')
        self.status, self.guard, self.input = {}, {}, None
        self.last_reply, self.pending = '', {}
        self.selection_ack = self.guard_received = self.status_received = 0.
        self.create_subscription(String,'/piper_servo/gamepad/backend_status',self.on_status,1)
        self.create_subscription(String,'/piper_servo/guard/status',self.on_guard,1)
        self.create_subscription(GamepadInput,'/piper_servo/gamepad/input',self.on_input,1)

    def on_status(self, msg):
        try:
            data = _decode_snapshot(msg)
            _validate_status(data)
            received = time.monotonic()
            # A delayed DDS sample is already partly aged when Qt dispatches it.
            # Keep older publishers without a clock field compatible.
            if 'published_wall_s' in data:
                stamp = data['published_wall_s']
                if not _number(stamp):
                    return
                age = time.time() - stamp
                if not -.1 <= age <= .35:
                    return
                previous = self.status.get('published_wall_s')
                if previous is not None and stamp <= previous and received-self.status_received <= .35:
                    return
                received -= max(0., age)
            self.status, self.status_received = data, received
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError):
            return

    def on_guard(self, msg):
        try:
            self.guard = _decode_snapshot(msg)
            self.guard_received = time.monotonic()
        except (ValueError, TypeError, RecursionError):
            return

    def on_input(self, msg):
        received = time.monotonic()
        stamp = msg.header.stamp
        if msg.connected and (stamp.sec or stamp.nanosec):
            age = (self.get_clock().now().nanoseconds - stamp.sec * 1_000_000_000 - stamp.nanosec) * 1e-9
            if age < -.1:
                self.input = None
                return
            received -= max(0., age)
        self.input={'guid':msg.guid,'generation':msg.generation,'sequence':msg.sequence,
            'source':msg.source,'device_name':msg.device_name,'connection_type':msg.connection_type,
            'connected':msg.connected,'link_verified':msg.link_verified,
            'mapping_verified':msg.mapping_verified,
            'axes':tuple(msg.axes),'dpad':tuple(msg.dpad),'lb':msg.lb,'b':msg.b,'home':msg.home,
            'received_at':received}

    def heartbeat(self):
        self.pub_ui.publish(Float64(data=time.time()))
    def set_speed(self,value):
        self.pub_speed.publish(Float64(data=float(value)))
    def real_stop_fallback(self, requests):
        now = time.monotonic()
        confirmed = 0
        for name, client, request in (('gate', self.real_gate, SetBool.Request(data=False)),
                                      ('hold', self.real_hold, Trigger.Request())):
            if name in requests:
                future, sent = requests[name]
                if future.done() and not future.cancelled() and future.exception() is None and future.result().success:
                    confirmed += 1
                    continue
                if now - sent < 1.:
                    continue
                if not future.done():
                    client.remove_pending_request(future)
                    future.cancel()
                del requests[name]
            if client.service_is_ready():
                requests[name] = client.call_async(request), now
        return confirmed == 2

    def _discard(self, key, *, timeout):
        # Pop before cancellation. A Future can run its callback immediately,
        # or much later when a replacement with the same key already exists.
        future, _, client, callback = self.pending.pop(key)
        try:
            client.remove_pending_request(future)
        except Exception:
            # rclpy may already have removed it when queuing the response.
            pass
        if not future.done():
            future.cancel()
        if timeout:
            self.last_reply = '控制请求超时，请核对实际状态'
            if callback:
                callback(False, self.last_reply)

    def _expire_pending(self, now=None):
        now = time.monotonic() if now is None else now
        for key, entry in list(self.pending.items()):
            # Earlier callbacks in this loop may themselves submit a request.
            if self.pending.get(key) is entry and now - entry[1] >= self.PENDING_TIMEOUT_S:
                self._discard(key, timeout=True)

    def _send(self, key, client, request, callback, *, selection):
        self._expire_pending()
        message = ''
        if key in self.pending and key not in ('stop', 'shutdown'):
            message = '控制选择请求正在处理中' if selection else '控制请求正在处理中'
        elif not client.service_is_ready():
            message = '控制选择服务尚未就绪' if selection else '专用手柄后端尚未就绪'
        else:
            try:
                future = client.call_async(request)
            except Exception as exc:
                message = f'请求发送失败：{exc}'
        if message:
            self.last_reply = message
            if callback:
                callback(False, message)
            return None
        # Repeated stop/shutdown requests must still be sent. Retire the old
        # local reply handler only after the replacement has been dispatched.
        if key in self.pending:
            self._discard(key, timeout=False)
        sent_at = time.monotonic()
        self.pending[key] = (future, sent_at, client, callback)

        def completed(f):
            if self.pending.get(key, (None,))[0] is not f:
                return
            now = time.monotonic()
            if now - sent_at >= self.PENDING_TIMEOUT_S:
                self._discard(key, timeout=True)
                return
            self.pending.pop(key)
            success = False
            if f.cancelled():
                self.last_reply = '控制请求已取消，请核对实际状态'
            else:
                try:
                    result = f.result()
                    self.last_reply = result.message
                    success = bool(result.success)
                except Exception as exc:
                    self.last_reply = f'请求失败：{exc}'
            if success and selection and key != 'teach_return':
                self.selection_ack = now
            if callback:
                callback(success, self.last_reply)

        future.add_done_callback(completed)
        return future

    def request(self, name, callback=None):
        if name not in self.SERVICES:
            raise ValueError('unknown gamepad request')
        return self._send(name, self.request_clients[name], Trigger.Request(), callback, selection=False)

    def teach_return(self, owner, joints, scale, callback):
        request = GamepadTeachReturn.Request(request_id=owner, joints=list(joints), speed_scale=scale)
        return self._select('teach_return', self.teach_client, request, callback)

    def cancel_teach_return(self, owner):
        if self.teach_client.service_is_ready():
            self.teach_client.call_async(GamepadTeachReturn.Request(request_id=owner, cancel=True))

    def keep_teach_alive(self, owner):
        self.teach_lease.publish(UInt64(data=owner))

    def select_control(self,control_mode,joint_index,callback=None):
        ControlSelection.validate_choice(control_mode, joint_index)
        return self._select('select_control', self.selection_client, SelectGamepadControl.Request(
            control_mode=control_mode, joint_index=joint_index), callback)

    def select_tcp(self,name,callback=None):
        return self._select('select_tcp', self.tcp_client, SelectGamepadTcp.Request(name=name), callback)

    def select_reference_frame(self, frame, callback=None):
        if frame not in ('base', 'tool'):
            raise ValueError('未知点动参考轴')
        return self._select('use_tool_axes', self.axes_client, SetBool.Request(data=frame == 'tool'), callback)

    def select_workframe(self, name, callback=None):
        return self._select('select_frame', self.workframe_client,
                            SelectGamepadFrame.Request(frame='work', workframe_name=name), callback)

    def set_step(self, enabled, linear_m, angular_rad, callback=None):
        request = SetGamepadStep.Request(enabled=enabled, linear_m=linear_m, angular_rad=angular_rad)
        return self._select('set_step', self.step_client, request, callback)

    def _select(self, key, client, request, callback):
        return self._send(key, client, request, callback, selection=True)

    def spin(self):
        self._expire_pending()
        # Drain the input/status burst without letting ROS monopolize Qt.
        deadline=time.monotonic()+.004
        for _ in range(16):
            if time.monotonic()>=deadline:
                break
            rclpy.spin_once(self,timeout_sec=0.)


def init_bridge():
    if not rclpy.ok(): rclpy.init()
    return GamepadBridge()
