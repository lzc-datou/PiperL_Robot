"""Nonblocking Qt-thread ROS bridge for gamepad controls and status snapshots."""
import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String, UInt64
from std_srvs.srv import Trigger
from std_srvs.srv import SetBool
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import GamepadTeachReturn, SelectGamepadControl, SelectGamepadTcp, SelectGamepadFrame, SetGamepadStep
from .core import ControlSelection


class GamepadBridge(Node):
    SERVICES={'start','end','stop','recover','shutdown'}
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
        self.status={}; self.guard={}; self.input=None; self.last_reply=''; self.pending={}; self.guard_received=0.; self.status_received=0.
        self.create_subscription(String,'/piper_servo/gamepad/backend_status',self.on_status,10)
        self.create_subscription(String,'/piper_servo/guard/status',self.on_guard,10)
        self.create_subscription(GamepadInput,'/piper_servo/gamepad/input',self.on_input,10)

    def on_status(self,msg):
        try:
            self.status=json.loads(msg.data)
            self.status_received=time.monotonic()
        except (ValueError,TypeError): pass
    def on_guard(self,msg):
        try: self.guard=json.loads(msg.data)
        except (ValueError,TypeError): pass
        self.guard_received=time.monotonic()
    def on_input(self,msg):
        self.input={'guid':msg.guid,'generation':msg.generation,'sequence':msg.sequence,
            'source':msg.source,'device_name':msg.device_name,'connection_type':msg.connection_type,
            'connected':msg.connected,'link_verified':msg.link_verified,
            'mapping_verified':msg.mapping_verified,
            'axes':tuple(msg.axes),'dpad':tuple(msg.dpad),'lb':msg.lb,'b':msg.b,'home':msg.home,
            'received_at':time.monotonic()}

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

    def request(self,name,callback=None):
        if name not in self.SERVICES: raise ValueError('unknown gamepad request')
        client=self.request_clients[name]
        if not client.service_is_ready():
            self.last_reply='专用手柄后端尚未就绪'
            if callback: callback(False,self.last_reply)
            return None
        future=client.call_async(Trigger.Request())
        self.pending[name]=future
        def completed(f):
            try:
                result=f.result(); self.last_reply=result.message
                success=bool(result.success)
            except Exception as exc:
                self.last_reply=f'请求失败：{exc}'; success=False
            self.pending.pop(name,None)
            if callback: callback(success,self.last_reply)
        future.add_done_callback(completed)
        return future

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

    def _select(self,key,client,request,callback):
        if not client.service_is_ready():
            self.last_reply='控制选择服务尚未就绪'
            if callback: callback(False,self.last_reply)
            return None
        if key in self.pending:
            self.last_reply='控制选择请求正在处理中'
            if callback: callback(False,self.last_reply)
            return None
        future=client.call_async(request)
        self.pending[key]=future
        def completed(result_future):
            try:
                result=result_future.result(); self.last_reply=result.message
                success=bool(result.success)
            except Exception as exc:
                self.last_reply=f'选择请求失败：{exc}'; success=False
            self.pending.pop(key,None)
            if callback: callback(success,self.last_reply)
        future.add_done_callback(completed)
        return future

    def spin(self):
        # Drain the input/status burst without letting ROS monopolize Qt.
        deadline=time.monotonic()+.004
        for _ in range(16):
            if time.monotonic()>=deadline:
                break
            rclpy.spin_once(self,timeout_sec=0.)


def init_bridge():
    if not rclpy.ok(): rclpy.init()
    return GamepadBridge()
