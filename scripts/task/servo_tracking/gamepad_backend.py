"""Backend-owned joint and base-frame TCP velocity teleoperation."""
from dataclasses import dataclass
import json
import os
import sys
import time
ROOT = os.environ.get('PIPERL_ROOT')
if ROOT and ROOT not in sys.path: sys.path.insert(0, ROOT)
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String, UInt64
from std_srvs.srv import Trigger, SetBool
from moveit_msgs.srv import ServoCommandType
from control_msgs.msg import JointJog
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import GamepadCalibrationReturn, SelectGamepadControl, SelectGamepadTcp, PlanJointTarget
from .core import (JOINTS, SERVO_MAX_EXPECTED_LATENCY_S, FreshJoints, RobotModel, load_config,
                   damped_joint_velocity, joint_speed_limits, vector)
from .joint_motion import CALIBRATION_RETURN, CALIBRATION_RETURN_LEASE_S
from .stop_observer import StopObserver
from scripts.tools.gamepad_control.core import (
    CONTROL_MODE_LABELS, CONTROL_MODES, SELECTABLE_AXES,
    InputFrame, InputGate, map_velocity, map_single_axis_velocity, map_cartesian_axis_velocity, input_is_neutral,
    ControlState, ControlSelection, VelocityIntentFilter, stop_confirmed_for_generation,
    home_input_neutral)
from scripts.tools.gamepad_control.motion import limit_joint_velocity
from scripts.tools.gamepad_control.settings import load_tool_config
from scripts.tools.gamepad_control.tcp_profiles import TCP_PROFILES_PATH, builtin_tcp_profiles, load_tcp_profiles


HOME_STATES = ('HOME_ARMING', 'HOME_PLANNING', 'HOMING')
HOME_HOLD_SECONDS = 1.0
HOME_SPEED_SCALE = .10


@dataclass
class CalibrationReturn:
    request_id: int
    joints: tuple
    received: float
    resume_phase: str
    state: str = 'waiting'
    message: str = '正在准备回到记录点'


class GamepadBackend(Node):
    def __init__(self):
        super().__init__('gamepad_backend')
        for name, default in (('config_file',''),('robot_description',''),('mode','sim'),('gamepad_config',''),
                              ('tcp_profiles_file', str(TCP_PROFILES_PATH))):
            self.declare_parameter(name, default)
        self.mode = self.get_parameter('mode').value
        self.config = load_config(self.get_parameter('config_file').value)
        gp_path = self.get_parameter('gamepad_config').value
        self.gp = load_tool_config(gp_path)
        self.intent_filter = VelocityIntentFilter(self.gp['input_filter_time_constant_s'])
        self.requested_tcp_velocity = self.filtered_tcp_velocity = (0.,)*6
        self.requested_joint_velocity = self.filtered_joint_velocity = (0.,)*6
        self.bound_scale = 1.
        self.selection = ControlSelection(speed_scales={
            name: self.gp['default_speed_scale'] for name in CONTROL_MODES})
        self.selection_observer = StopObserver(self.gp['stop_settle_window_s'], self.gp['stop_joint_span_rad'])
        self.robot_description = self.get_parameter('robot_description').value
        self.tcp_profiles_file = self.get_parameter('tcp_profiles_file').value
        self.builtin_tcps = builtin_tcp_profiles(self.config['tcp_offset'])
        self.active_tcp = self.builtin_tcps[-1]
        self.model = self._tcp_model(self.active_tcp)
        self.feedback = FreshJoints()
        self.queued_motion = None
        self.input_gate = InputGate(self.gp['input_timeout_s'])
        self.control = ControlState(self.gp['neutral_dwell_s'], self.gp['deadzone'])
        self.input = None; self.input_seen = 0.; self.input_error = '等待手柄输入'
        self.device_name=''; self.connection_type='unknown'; self.input_source=''
        self.ui_seen = 0.
        self.session = 0; self.epoch = 0; self.permit_future = None
        self.phase, self.reason = 'WAITING', '等待手柄与反馈'
        self.guard_state, self.guard_status = 'unknown', {}
        self.guard_seen=0.
        self.after_stop = 'ARMED'; self.stop_started = 0.; self.disable_future = None
        self.stop_generation_required = 0
        self.stop_reason = ''
        self.home_hold_started = None
        self.home_plan_id = ''
        self.home_future = None
        self.home_requested_at = 0.
        self.home_guard_seen = False
        self.calibration_return = None
        self.velocity_config = dict(self.config)
        # The launch file already merged task/gamepad limits. Do not replace
        # that effective minimum with the raw tool setting here.
        self.jog_pub = self.create_publisher(JointJog, 'servo_node/delta_joint_cmds', 1)
        self.heartbeat = self.create_publisher(Float64, 'backend/heartbeat', 1)
        self.status_pub = self.create_publisher(String, 'gamepad/backend_status', 10)
        self.guard_client = self.create_client(SetBool, 'guard/enable')
        self.home_client = self.create_client(PlanJointTarget, 'guard/plan_joint_target')
        self.servo_switch = self.create_client(ServoCommandType, 'servo_node/switch_command_type')
        self.servo_switch_future = None
        self.servo_switched = False
        self.create_subscription(GamepadInput, 'gamepad/input', self.on_input, 10)
        self.create_subscription(JointState, 'feedback/joint_states' if self.mode == 'real' else 'commanded_joint_states', self.on_feedback, 1)
        self.create_subscription(JointState, 'guard/trajectory_tail', self.on_trajectory_tail, 1)
        self.create_subscription(String, 'guard/status', self.on_guard, 1)
        self.create_subscription(Float64, 'gamepad/ui_heartbeat', self.on_ui_heartbeat, 1)
        self.create_subscription(Float64, 'gamepad/speed_scale', self.on_speed, 1)
        self.create_subscription(UInt64, 'gamepad/calibration_return_heartbeat', self.on_calibration_return_heartbeat, 1)
        self.create_service(Trigger, 'gamepad/start', self.start_session)
        self.create_service(Trigger, 'gamepad/end', self.end_session)
        self.create_service(Trigger, 'gamepad/stop', self.stop_session)
        self.create_service(Trigger, 'gamepad/recover', self.recover_session)
        self.create_service(SelectGamepadControl, 'gamepad/select_control', self.select_control)
        self.create_service(SelectGamepadTcp, 'gamepad/select_tcp', self.select_tcp)
        self.create_service(GamepadCalibrationReturn, 'gamepad/calibration_return', self.set_calibration_return)
        self.create_timer(1./self.gp['control_rate_hz'], self.tick)
        self.create_timer(.1, self.publish_status)

    def on_feedback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        previous = self.feedback.stamp
        self.feedback.update(msg.name, msg.position, stamp)
        if self.feedback.stamp > previous and not self.feedback.error:
            self.selection_observer.observe(self.feedback.stamp, self.feedback.received, self.feedback.q)

    def on_trajectory_tail(self, msg):
        if self.phase != 'ACTIVE' or self.guard_state != 'running' or list(msg.name) != JOINTS:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        timeout = self.config['command_timeout']
        if (not -timeout <= time.time() - stamp <= timeout or
                (self.queued_motion is not None and stamp <= self.queued_motion[2])):
            return
        try:
            position = self.model.check_joints(msg.position)
            velocity = vector(msg.velocity, len(JOINTS))
        except ValueError:
            return
        self.queued_motion = position, velocity, stamp, time.monotonic()

    def _queued_braking(self, now):
        if self.queued_motion is None:
            return None
        position, velocity, _, received = self.queued_motion
        # Include Servo's unpublished knot and the next gamepad command tick.
        # An old sample can only make this bound more restrictive until a
        # fresh sample or a new control session replaces it.
        delay = (2. / self.config['rate'] + 1. / self.gp['control_rate_hz'] +
                 min(now - received, self.config['command_timeout']))
        return position, velocity, delay

    @property
    def speed_scale(self):
        return self.selection.speed_scale

    def on_ui_heartbeat(self, msg):
        if 0 <= time.time()-msg.data < self.gp['gui_timeout_s']:
            self.ui_seen = time.monotonic()

    def on_speed(self, msg):
        if (self.phase not in ('WAITING', 'ARMED') or not self._fresh_input() or
                self.input.lb or self.input.b or self.input.home):
            return
        try:
            self.selection.set_speed(msg.data)
        except ValueError:
            return

    def _selection_ready(self, allow_navigation=False, *, during_return=False):
        now = time.monotonic()
        if (self.phase not in ('WAITING', 'ARMED') or
                (not during_return and self._active_calibration_return() is not None) or
                not self._healthy() or
                not self._fresh_input() or not input_is_neutral(
                    self.input, self.gp['deadzone'], allow_navigation) or
                not self.ui_seen or now - self.ui_seen > self.gp['gui_timeout_s'] or
                not self.guard_seen or now - self.guard_seen > .35 or
                self.guard_state not in ('idle', 'fault', 'paused', 'holding') or
                not self.guard_status.get('gate_closed', False) or
                self.guard_status.get('other_action_active', False)):
            return False
        if self.stop_started and not (
                self.guard_status.get('stop_confirmed') and
                int(self.guard_status.get('stop_generation', 0)) >= self.stop_generation_required):
            return False
        return self.selection_observer.confirmed(now, self.config['feedback_timeout'])

    def _apply_selection(self, control_mode, axis_index, allow_navigation=False):
        try:
            ControlSelection.validate_choice(control_mode, axis_index)
            if not self._selection_ready(allow_navigation):
                return False, '请等待停稳，松开 LB/B/Y 并让摇杆回中后切换'
            if not self.selection.select(control_mode, axis_index):
                return True, '当前选择已生效'
        except ValueError as exc:
            return False, str(exc)
        self._reset_selection_motion()
        axes = SELECTABLE_AXES.get(control_mode)
        axis_label = axes[axis_index-1] if axes else '基座坐标系'
        self.reason = f'{CONTROL_MODE_LABELS[control_mode]} · {axis_label}。松开方向键并回中后重新按 LB'
        return True, self.reason

    def _reset_selection_motion(self):
        self.epoch += 1
        self._publish_zero()
        # A selection never opens the guard. Its next enable must execute the
        # existing hold/sync/unpause barrier, which clears Servo's rolling state.
        self.control.start()
        if self.phase == 'WAITING':
            self.control = ControlState(self.gp['neutral_dwell_s'], self.gp['deadzone'])

    def select_control(self, request, response):
        # The existing wire field carries a per-mode 1-based axis index.
        response.success, response.message = self._apply_selection(request.control_mode, request.joint_index)
        response.revision = self.selection.revision
        self.publish_status()
        return response

    def _tcp_model(self, profile):
        return RobotModel(self.robot_description, tip='link6', tip_offset=profile.model_offset())

    def select_tcp(self, request, response):
        response.success = False
        if not self._selection_ready():
            response.message = '请等待停稳，松开 LB/B/Y 并让摇杆和方向键回中后切换 TCP'
            return response
        try:
            profile = next((item for item in self.builtin_tcps if item.name == request.name), None)
            if profile is None:
                profile = next((item for item in load_tcp_profiles(self.tcp_profiles_file)
                                if item.name == request.name), None)
            if profile is None:
                raise ValueError('未找到该 TCP，请刷新列表')
            if profile != self.active_tcp:
                model = self._tcp_model(profile)
                self.active_tcp, self.model = profile, model
                self._reset_selection_motion()
                self.reason = f'TCP 已切换到 {profile.name}。回中后重新按 LB'
            response.success = True
            response.message = f'当前 TCP · {profile.name}'
        except (ValueError, OSError) as exc:
            response.message = str(exc)
        self.publish_status()
        return response

    def _active_calibration_return(self):
        motion = self.calibration_return
        return motion if motion is not None and motion.state in ('waiting', 'moving') else None

    def _joint_move_label(self):
        return '标定回位' if self._active_calibration_return() is not None else '回零'

    def _joint_move_resume_phase(self):
        motion = self._active_calibration_return()
        return motion.resume_phase if motion is not None else 'ARMED'

    def on_calibration_return_heartbeat(self, msg):
        motion = self._active_calibration_return()
        if motion is not None and msg.data == motion.request_id:
            motion.received = time.monotonic()

    def set_calibration_return(self, request, response):
        response.success = False
        motion = self._active_calibration_return()
        if request.cancel:
            if motion is not None and request.request_id == motion.request_id:
                self._begin_stop(motion.resume_phase, '已取消标定回位')
            response.success, response.message = True, '已处理取消回位请求'
        elif motion is not None:
            response.message = '已有待完成的标定回位请求'
        elif not request.request_id:
            response.message = '缺少标定回位请求标识'
        elif not self.servo_switched or not self._selection_ready() or not self.guard_status.get('can_plan'):
            response.message = '松开 LB/B/Y 并回中，等机械臂停稳和 Guard 就绪后再回位'
        else:
            try:
                goal = self.model.check_joints(request.joints)
                self.calibration_return = CalibrationReturn(request.request_id, tuple(goal),
                                                            time.monotonic(), self.phase)
                response.success, response.message = True, self.calibration_return.message
            except ValueError as exc:
                response.message = f'选中记录点不可用于关节规划：{exc}'
        self.publish_status()
        return response

    def on_guard(self, msg):
        try: self.guard_status = json.loads(msg.data)
        except (ValueError, TypeError): return
        self.guard_seen=time.monotonic()
        self.guard_state = self.guard_status.get('state','unknown')
        if self.guard_state != 'running':
            self.queued_motion = None
        if self.phase in ('HOME_PLANNING', 'HOMING'):
            self._observe_home_status()
        if self.phase == 'PREPARING' and self.guard_state == 'running':
            if self._current_permit():
                self.phase, self.reason = 'ACTIVE', '控制中 · 松开 LB 停止'
            else:
                self._begin_stop('LOCKED','准备完成前许可已撤销')
        if self.phase == 'ACTIVE' and self.guard_state == 'running':
            self.reason = ('关节方向受限 · 可反向退回 · 松开 LB 停止'
                           if self.guard_status.get('joint_bound_limited') or self.bound_scale < .999 else
                           '控制中 · 松开 LB 停止')
        stop_generation = int(self.guard_status.get('stop_generation', 0))
        stop_requested_at = float(self.guard_status.get('stop_requested_at', 0.))
        stop_is_current = (stop_generation >= self.stop_generation_required and
                           stop_requested_at >= self.stop_started-.10)
        if (self.phase == 'STOPPING' and self.guard_status.get('stop_confirmed') and stop_is_current
                and not self.guard_status.get('pending_joint_actions', 0)):
            if self.after_stop == 'ARMED':
                error = self._stop_resume_error(time.monotonic())
                if error:
                    self.after_stop, self.stop_reason = 'LOCKED', error
            self.phase, self.reason = self.after_stop, self.stop_reason or self.guard_status.get('reason','已停止')
            if self.phase == 'ARMED':
                self.control.start()
            elif self.phase == 'WAITING':
                self.control = ControlState(self.gp['neutral_dwell_s'], self.gp['deadzone'])
        if self.phase == 'STOP_UNKNOWN' and self.guard_status.get('stop_confirmed') and stop_is_current:
            self.phase, self.reason = 'LOCKED', '停止已确认；请检查后手动恢复'
        # A transient idle status can still be queued when the prepare service
        # has been accepted but its first pausing status has not arrived.  Do
        # not revoke that in-flight request; a rejected service is handled by
        # _prepared(), and idle after ACTIVE remains a hard stop.
        if ((self.phase == 'PREPARING' and self.guard_state in ('fault','paused','holding')) or
                (self.phase == 'ACTIVE' and self.guard_state in ('fault','paused','holding','idle'))):
            self._begin_stop('LOCKED','独立 guard 已撤销执行许可：'+str(self.guard_status.get('reason','状态异常')),
                             guard_already_stopped=self.guard_state in ('fault','paused','holding'))

    def _fresh_input(self):
        return (self.input is not None and self.input.connected and
                time.monotonic()-self.input_seen <= self.gp['input_timeout_s'])

    def _healthy(self):
        try:
            q = self.feedback.get(self.config['feedback_timeout'])
            self.model.check_feedback(q, self.config.get('zero_feedback_tolerance',0.) if self.mode == 'real' else 0.)
            return True
        except ValueError:
            return False

    def _current_permit(self):
        return (self._fresh_input() and self.input.lb and not self.input.b and
                self.ui_seen > 0 and time.monotonic()-self.ui_seen <= self.gp['gui_timeout_s'])

    def _stop_resume_error(self, now):
        # A normal release may return to ARMED only while the observation
        # chain stays healthy. LB/Y themselves are deliberately not required.
        if not self._fresh_input():
            return '停止确认期间手柄输入中断'
        if not self._healthy():
            return '停止确认期间关节反馈中断'
        if not self.ui_seen or now-self.ui_seen > self.gp['gui_timeout_s']:
            return '停止确认期间界面心跳中断'
        if not self.guard_seen or now-self.guard_seen > .35:
            return '停止确认期间独立 guard 状态中断'
        if self.mode == 'real' and (not self.input.link_verified or
                not self.input.mapping_verified or self.input_source == 'fixture'):
            return '停止确认期间输入链路或映射未通过实机验证'
        return ''

    def on_input(self, msg):
        now = time.monotonic()
        motion = self._active_calibration_return()
        dpad_was_released = self._fresh_input() and not any(self.input.dpad)
        try:
            frame = InputFrame(msg.guid, int(msg.generation), int(msg.sequence), now,
                tuple(msg.axes), tuple(int(value) for value in msg.dpad), bool(msg.lb), bool(msg.b),
                bool(msg.connected), bool(msg.link_verified), bool(msg.mapping_verified),
                home=bool(msg.home))
            self.input_gate.accept(frame, now=now)
            self.input, self.input_seen, self.input_error = frame, now, ''
            self.device_name=msg.device_name; self.connection_type=msg.connection_type; self.input_source=msg.source
        except ValueError as exc:
            self.input_error = str(exc)
            self.input = None
            self.input_seen = 0.
            if '连接已变化' in str(exc):
                self.input = frame
                self.input_seen = now
            if motion is not None or self.phase in ('ACTIVE','PREPARING','ARMED','STOPPING','STOP_UNKNOWN') + HOME_STATES:
                self._begin_stop('LOCKED', self.input_error)
            return
        if self.mode == 'real' and (msg.source == 'fixture' or not msg.link_verified or not msg.mapping_verified):
            if motion is not None or self.phase in ('ACTIVE','PREPARING','ARMED','STOPPING','STOP_UNKNOWN') + HOME_STATES:
                self._begin_stop('LOCKED','该输入链路未通过实机失联验证')
            return
        if frame.b:
            self._begin_stop('LOCKED','手柄 B 停止锁定')
            return
        if motion is not None:
            if not input_is_neutral(frame, self.gp['deadzone']):
                self._begin_stop(motion.resume_phase, '检测到手柄操作，已取消标定回位')
            return
        if self.phase in HOME_STATES or (self.phase == 'STOPPING' and self.after_stop == 'HOME_ARMING'):
            if not self._home_permit():
                self._begin_stop('ARMED', '回零已取消，松开 LB/Y 并回中后重新操作')
            return
        if frame.home:
            # Y consumes the input before Jog. Holding it never starts ordinary
            # motion, and a canceled/completed home needs a new neutral cycle.
            if self.phase in ('ARMED', 'ACTIVE', 'PREPARING'):
                if not home_input_neutral(frame, self.gp['deadzone']):
                    self._begin_stop('ARMED', '回零需要摇杆和方向键回中，请松开 LB/Y 后重试')
                elif frame.lb and self.control.neutral_seen:
                    self._begin_stop('HOME_ARMING', '等待停稳，随后保持 LB + Y 1 秒回零')
                elif not frame.lb and self.control.neutral_seen:
                    self.reason = '保持 Y 并按住 LB 1 秒回零 · 速度 10%'
                else:
                    self.reason = '请先松开 LB/Y 并让摇杆回中，再按住 LB + Y'
            return
        mode = self.selection.control_mode
        if mode in SELECTABLE_AXES and dpad_was_released and sum(frame.dpad) == 1:
            up, down, left, right = frame.dpad
            row, column = divmod(self.selection.axis_index - 1, 3)
            row += down - up
            column += right - left
            if 0 <= row < 2 and 0 <= column < 3:
                self._apply_selection(mode, row * 3 + column + 1, allow_navigation=True)
        if self.phase in ('ACTIVE','PREPARING'):
            if not frame.lb:
                self._begin_stop('ARMED','已松开 LB，等待停稳确认')
            return
        if self.phase == 'ARMED':
            self.control.update(frame, healthy=self._healthy(), now=now)
            if self.control.state == 'LOCKED':
                self._begin_stop('LOCKED', self.control.reason)
                return
            if not frame.lb and ControlState.neutral(frame, self.gp['deadzone']):
                self.reason = '等待按住 LB' if self.control.neutral_seen else '请先松开 LB 并保持摇杆回中'
            elif frame.lb:
                if self.control.state == 'ACTIVE':
                    self._begin_prepare()
                else:
                    self.reason = '请松开 LB 并让摇杆回中至少 150 ms'

    def _begin_prepare(self):
        if not self._healthy() or not self._fresh_input() or not self.input.lb:
            self.reason = '准备条件未满足：检查反馈、输入和 LB'
            return
        if self.mode == 'real' and (not self.input.link_verified or not self.input.mapping_verified):
            self._begin_stop('LOCKED','实机模式拒绝未验证的输入链路或映射')
            return
        if self.guard_state not in ('idle','fault','paused','holding'):
            self.reason = f'等待看门狗可准备（当前 {self.guard_state}）'
            return
        if not self.guard_client.service_is_ready():
            self.reason = '独立看门狗服务尚未就绪'
            return
        self.phase, self.reason = 'PREPARING','正在同步控制器；不会重放旧输入'
        self.queued_motion = None
        self.intent_filter.reset()
        self.selection_observer.reset()
        self.epoch += 1; epoch=self.epoch
        future = self.guard_client.call_async(SetBool.Request(data=True))
        self.permit_future = future
        future.add_done_callback(lambda f, e=epoch: self._prepared(f,e))

    def _prepared(self, future, epoch):
        # DDS may deliver running status before the enable service future.
        # A successful reply in this same ACTIVE epoch is still current.
        if epoch != self.epoch or self.phase not in ('PREPARING', 'ACTIVE'):
            try:
                if future.result().success: self._request_guard(False)
            except Exception: pass
            return
        try: response=future.result()
        except Exception as exc:
            self._begin_stop('LOCKED',f'看门狗准备请求失败：{exc}'); return
        if not response.success:
            if self.phase == 'ACTIVE':
                self._begin_stop('LOCKED', '看门狗许可响应与运行状态不一致：'+response.message)
                return
            # Guard rejections are fail-closed and happen before the executor
            # opens its gate. Keep the session armed so transient startup
            # readiness (for example, the JTC subscriber coming online) does
            # not force a recovery cycle. Require a fresh neutral + LB press.
            self.control.start()
            self.get_logger().warning('看门狗拒绝准备：'+response.message)
            self.phase, self.reason = 'ARMED', '看门狗暂不可准备：'+response.message+'；松开 LB、回中后重试'
            return
        if self.phase == 'PREPARING':
            self.reason='等待看门狗同步完成'

    def _request_guard(self, enabled):
        if self.guard_client.service_is_ready():
            return self.guard_client.call_async(SetBool.Request(data=enabled))
        return None

    def _home_permit(self):
        if self._active_calibration_return() is not None:
            return self._fresh_input() and input_is_neutral(self.input, self.gp['deadzone'])
        return (self._current_permit() and self.input.home and
                home_input_neutral(self.input, self.gp['deadzone']))

    def _tick_home(self, now):
        label = self._joint_move_label()
        if not self._fresh_input():
            self._begin_stop('LOCKED', f'{label}期间手柄输入超时或断开')
        elif not self._healthy():
            self._begin_stop('LOCKED', f'{label}期间关节反馈缺失或超时')
        elif not self.guard_seen or now-self.guard_seen > .35:
            self._begin_stop('LOCKED', f'{label}期间独立 Guard 状态中断')
        elif not self.ui_seen or now-self.ui_seen > self.gp['gui_timeout_s']:
            self._begin_stop('LOCKED', f'{label}期间手柄界面心跳中断')
        elif self.mode == 'real' and (not self.input.link_verified or
                not self.input.mapping_verified or self.input_source == 'fixture'):
            self._begin_stop('LOCKED', f'{label}的输入链路或映射未通过实机验证')
        elif self.input.b:
            self._begin_stop('LOCKED', '手柄 B 停止锁定')
        elif not self._home_permit():
            reason = '检测到手柄操作，已取消标定回位' if self._active_calibration_return() else '回零已取消'
            self._begin_stop(self._joint_move_resume_phase(), reason)
        elif self.phase == 'HOME_ARMING':
            ready = (self.guard_status.get('gate_closed') and
                     'epoch' in self.guard_status and
                     stop_confirmed_for_generation(self.guard_status, self.stop_generation_required) and
                     self.guard_status.get('can_plan') and
                     not self.guard_status.get('pending_joint_actions', 0))
            if not ready:
                self.home_hold_started = None
                self.reason = '等待停稳、控制门关闭和旧动作结束；请保持 LB + Y'
            else:
                if self.home_hold_started is None:
                    self.home_hold_started = now
                remaining = max(0., HOME_HOLD_SECONDS-(now-self.home_hold_started))
                self.reason = f'保持 LB + Y {remaining:.1f} 秒后{label} · 速度 10%'
                if remaining == 0.:
                    self._begin_home_plan(now)
        elif self.phase in ('HOME_PLANNING', 'HOMING'):
            if self.home_future is not None and not self.home_future.done() and now-self.home_requested_at > 3.:
                self._begin_stop('LOCKED', f'{label}请求响应超时，已撤销执行许可')
            elif (self.home_plan_id and not self.home_guard_seen and
                  now-self.home_requested_at > 1.):
                self._begin_stop('LOCKED', f'未收到本次{label}计划状态，已撤销执行许可')

    def _begin_home_plan(self, now):
        motion = self._active_calibration_return()
        label = self._joint_move_label()
        if not self.home_client.service_is_ready():
            self._begin_stop(self._joint_move_resume_phase(), f'{label}规划服务未就绪')
            return
        self.epoch += 1
        epoch = self.epoch
        self.phase, self.reason = 'HOME_PLANNING', f'正在规划{label}路径'
        self.home_requested_at = now
        self.home_plan_id, self.home_guard_seen = '', False
        self._publish_zero()
        self.selection_observer.reset()
        if motion is not None:
            motion.state = 'moving'
        request = PlanJointTarget.Request(joints=list(motion.joints) if motion else [0.]*6,
            speed_scale=HOME_SPEED_SCALE, purpose=CALIBRATION_RETURN if motion else 'home',
            target_revision=motion.request_id if motion else epoch, auto_execute=True,
            guard_epoch=int(self.guard_status['epoch']))
        self.home_future = self.home_client.call_async(request)
        self.home_future.add_done_callback(lambda f, e=epoch: self._home_planned(f, e))

    def _home_planned(self, future, epoch):
        if epoch != self.epoch or self.phase not in ('HOME_PLANNING', 'HOMING'):
            try:
                if future.result().success:
                    self._request_guard(False)
            except Exception:
                pass
            return
        label = self._joint_move_label()
        try:
            response = future.result()
            if not response.success:
                self._begin_stop(self._joint_move_resume_phase(), f'{label}规划请求被拒绝：'+response.message)
                return
            if not response.plan_id:
                raise ValueError(f'缺少{label}计划身份')
            self.home_plan_id = response.plan_id
            self._observe_home_status()
        except Exception as exc:
            self._begin_stop('LOCKED', f'{label}规划请求失败：{exc}')

    def _observe_home_status(self):
        if self.phase not in ('HOME_PLANNING', 'HOMING'):
            return
        motion = self._active_calibration_return()
        label = self._joint_move_label()
        state = self.guard_state
        if state == 'paused' and self.guard_status.get('pause_cause') == 'gamepad_home_canceled':
            self._begin_stop(self._joint_move_resume_phase(), str(self.guard_status.get('reason') or f'{label}已取消'),
                             guard_already_stopped=True)
            return
        if state in ('fault', 'paused', 'holding'):
            self._begin_stop('LOCKED', f'{label}许可已撤销：'+str(self.guard_status.get('reason', state)),
                             guard_already_stopped=True)
            return
        if not self.home_plan_id:
            return
        if (self.guard_status.get('plan_id') == self.home_plan_id and
                self.guard_status.get('purpose') == (CALIBRATION_RETURN if motion else 'home') and
                int(self.guard_status.get('target_revision', -1)) == (motion.request_id if motion else self.epoch)):
            self.home_guard_seen = True
            if state == 'joint_done':
                # Normalize Guard back to idle and wait a new stop generation;
                # joint_done alone cannot authorize a new Jog session.
                if motion is not None:
                    motion.state, motion.message = 'done', '已到达选中记录点'
                    self._begin_stop(motion.resume_phase, motion.message)
                else:
                    self._begin_stop('ARMED', '已回零，松开 LB/Y 并回中后重新操作')
            elif state.startswith('joint_'):
                self.phase = 'HOMING' if state in ('joint_executing', 'joint_settling', 'joint_finishing') else 'HOME_PLANNING'
                reason = str(self.guard_status.get('reason', f'{label}处理中'))
                self.reason = reason if motion else reason+' · 请保持 LB + Y'
        elif self.home_guard_seen or (self.guard_status.get('plan_id') and state.startswith('joint_')):
            self._begin_stop('LOCKED', f'{label}计划身份发生变化，已撤销执行许可')

    def _begin_stop(self, destination, reason, guard_already_stopped=False):
        motion = self._active_calibration_return()
        if motion is not None and destination != 'HOME_ARMING':
            motion.state, motion.message = 'stopped', reason
        if self.phase == 'WAITING' and destination == 'WAITING': return
        if self.phase == 'LOCKED':
            generation = int(self.guard_status.get('stop_generation', 0))
            stopped_at = float(self.guard_status.get('stop_requested_at', 0.))
            if (self.guard_status.get('stop_confirmed') and
                    generation >= self.stop_generation_required and
                    stopped_at >= self.stop_started-.10):
                return
        if self.phase in ('STOPPING','STOP_UNKNOWN'):
            if destination in ('LOCKED','WAITING') or (self.after_stop == 'HOME_ARMING' and destination == 'ARMED'):
                self.after_stop=destination
                self.reason=self.stop_reason=reason
                self.home_hold_started = None
            return
        self.epoch += 1
        self.phase, self.reason, self.after_stop = 'STOPPING', reason, destination
        self.queued_motion = None
        self.stop_reason = reason
        self.home_hold_started = None
        self.home_plan_id, self.home_guard_seen = '', False
        self.home_future = None
        self.stop_started = time.monotonic()
        generation = int(self.guard_status.get('stop_generation', 0))
        self.stop_generation_required = generation if guard_already_stopped else generation+1
        self.get_logger().warning(f'手柄控制请求停止 [{destination}] {reason}')
        self._publish_zero()
        self.selection_observer.reset()
        self.disable_future = None if guard_already_stopped else self._request_guard(False)

    def _publish_zero(self):
        self.intent_filter.reset()
        self.requested_tcp_velocity = self.filtered_tcp_velocity = (0.,)*6
        self.requested_joint_velocity = self.filtered_joint_velocity = (0.,)*6
        self.bound_scale = 1.
        msg=JointJog(); msg.header.stamp=self.get_clock().now().to_msg()
        msg.joint_names=JOINTS; msg.velocities=[0.]*6
        msg.duration=.10
        self.jog_pub.publish(msg)

    def start_session(self, request, response):
        if self._active_calibration_return() is not None:
            response.success, response.message = False, '标定回位处理中'
            return response
        if self.phase != 'WAITING': response.success=False; response.message='当前已有会话或停止锁定'; return response
        if not self._fresh_input(): response.success=False; response.message='等待手柄连接和有效输入'; return response
        if not self.servo_switched: response.success=False; response.message='等待 MoveIt Servo 切换至 JOINT_JOG'; return response
        if not self._healthy(): response.success=False; response.message='等待新鲜关节反馈'; return response
        self.session += 1; self.control.start(); self.phase='ARMED'
        self.reason='请松开 LB 并让摇杆回中至少 150 ms'
        response.success=True; response.message=self.reason; return response

    def end_session(self, request, response):
        if self.phase == 'WAITING' and self._active_calibration_return() is None:
            response.success, response.message = True, '没有活动会话'
            return response
        self._begin_stop('WAITING','正在结束会话并确认停止')
        response.success=True; response.message=self.reason; return response

    def stop_session(self, request, response):
        self._begin_stop('LOCKED','软件停止锁定；等待实测停稳确认')
        response.success=True; response.message=self.reason; return response

    def recover_session(self, request, response):
        frame=self.input
        if self.phase not in ('LOCKED','STOP_UNKNOWN'):
            response.success=False; response.message='当前不是停止锁定状态'; return response
        if (not self.guard_seen or time.monotonic()-self.guard_seen > .35 or
                not stop_confirmed_for_generation(self.guard_status, self.stop_generation_required)):
            response.success=False; response.message='停止尚未得到新鲜实测反馈确认'; return response
        if (not self._healthy() or not self._fresh_input() or frame is None or frame.b or
                not ControlState.neutral(frame, self.gp['deadzone'])):
            response.success=False; response.message='请恢复新鲜反馈，松开 B/LB/Y 并让摇杆回中'; return response
        if self.mode == 'real' and (not frame.link_verified or not frame.mapping_verified or self.input_source == 'fixture'):
            response.success=False; response.message='当前输入链路或映射未通过实机验证'; return response
        self.epoch += 1; self.control.start(); self.phase='ARMED'; self.reason='恢复完成，等待 LB 松开回中后重新按下'
        response.success=True; response.message=self.reason; return response

    def tick(self):
        now=time.monotonic()
        self.heartbeat.publish(Float64(data=time.time()))
        motion = self._active_calibration_return()
        if motion is not None:
            if now-motion.received > CALIBRATION_RETURN_LEASE_S:
                self._begin_stop(motion.resume_phase, '标定窗口回位许可已撤销')
            elif motion.state == 'waiting' and self.guard_status.get('calibration_return_lease_id') == motion.request_id:
                if self._selection_ready(during_return=True) and self.guard_status.get('can_plan'):
                    self._begin_home_plan(now)
                else:
                    self._begin_stop(motion.resume_phase, '回位准备条件已改变，请停稳后重新点击')
        if not self.servo_switched:
            if self.servo_switch_future is None and self.servo_switch.service_is_ready():
                self.servo_switch_future = self.servo_switch.call_async(ServoCommandType.Request(
                    command_type=ServoCommandType.Request.JOINT_JOG))
            if self.servo_switch_future is not None and self.servo_switch_future.done():
                try:
                    result = self.servo_switch_future.result()
                    self.servo_switched = bool(result.success)
                    self.reason = ('MoveIt Servo 已切换至 JOINT_JOG' if self.servo_switched else
                                   'MoveIt Servo 拒绝 JOINT_JOG 模式')
                except Exception as exc:
                    self.reason = f'MoveIt Servo 模式切换失败：{exc}'
                self.servo_switch_future = None
            if not self.servo_switched:
                return
        if self.phase in ('PREPARING','ACTIVE'):
            if not self.guard_seen or now-self.guard_seen>.35: self._begin_stop('LOCKED','独立 guard 状态/心跳中断')
            elif self.guard_state!='running' and self.phase=='ACTIVE': self._begin_stop('LOCKED','guard 未处于 running 状态')
            elif not self._fresh_input(): self._begin_stop('LOCKED','手柄输入超过 200 ms 未更新')
            elif not self._healthy(): self._begin_stop('LOCKED','真实关节反馈缺失或超时')
            elif not self.ui_seen or now-self.ui_seen>self.gp['gui_timeout_s']:
                self._begin_stop('LOCKED','Qt 界面心跳超时')
            elif not self.input.lb or self.input.b:
                self._begin_stop('ARMED' if not self.input.lb else 'LOCKED','LB 许可撤销或按下 B')
        if self.phase in HOME_STATES or (self.phase == 'STOPPING' and self.after_stop == 'HOME_ARMING'):
            self._tick_home(now)
        if self.phase == 'STOPPING':
            if self.after_stop == 'ARMED':
                error = self._stop_resume_error(now)
                if error:
                    self._begin_stop('LOCKED', error)
            self._publish_zero()
            if now-self.stop_started > self.gp['stop_confirm_timeout_s']:
                self.phase='STOP_UNKNOWN'; self.reason='无法在期限内确认停稳；禁止恢复'
        if self.phase == 'ACTIVE' and self.guard_state == 'running':
            try:
                q=self.feedback.get(self.config['feedback_timeout'])
                self.model.check_feedback(q, self.config.get('zero_feedback_tolerance',0.) if self.mode=='real' else 0.)
                if self.selection.control_mode == 'single_axis':
                    index = self.selection.joint_index - 1
                    maximum = float(joint_speed_limits(self.velocity_config)[index])
                    target = map_single_axis_velocity(self.input, self.selection.joint_index,
                        self.speed_scale, self.gp['deadzone'], maximum, self.gp['response_exponent'])
                    self.requested_joint_velocity = target
                    velocity = self.intent_filter.update(target, now)
                    self.filtered_joint_velocity = velocity
                else:
                    if self.selection.control_mode == 'cartesian_axis':
                        twist = map_cartesian_axis_velocity(self.input, self.selection.cartesian_axis_index,
                            self.speed_scale, self.gp['deadzone'], self.gp['linear_speed_max'],
                            self.gp['angular_speed_max'], self.gp['response_exponent'])
                        if not any(twist):
                            self._publish_zero()
                            return
                    else:
                        twist = map_velocity(self.input, self.speed_scale,
                            self.gp['deadzone'], self.gp['linear_speed_max'], self.gp['angular_speed_max'],
                            self.gp['dpad_scale'], self.gp['response_exponent'])
                    self.requested_tcp_velocity = twist
                    twist=self.intent_filter.update(twist, now)
                    self.filtered_tcp_velocity = twist
                    velocity=damped_joint_velocity(q, twist, self.model, self.velocity_config, self.speed_scale)
                velocity, self.bound_scale = limit_joint_velocity(q, velocity, self.model.lower,
                    self.model.upper, self.config['joint_acceleration'], self.config['joint_margin'],
                    SERVO_MAX_EXPECTED_LATENCY_S + self.gp['input_filter_time_constant_s'] + 1./self.gp['control_rate_hz'],
                    queued=self._queued_braking(now))
                msg=JointJog(); msg.header.stamp=self.get_clock().now().to_msg()
                msg.joint_names=JOINTS; msg.velocities=list(velocity)
                msg.duration=float(self.gp['command_timeout_s'])
                self.jog_pub.publish(msg)
            except (ValueError, np.linalg.LinAlgError) as exc:
                self._begin_stop('LOCKED',f'速度映射/反馈校验失败：{exc}')
        elif self.phase not in ('ACTIVE','PREPARING'):
            self._publish_zero()

    def publish_status(self):
        now=time.monotonic(); data={'mode':self.mode,'state':self.phase,'reason':self.reason,
            'control_mode':self.selection.control_mode,'selected_joint':self.selection.joint_index,
            'selected_cartesian_axis':self.selection.cartesian_axis_index,
            'selection_revision':self.selection.revision,'selection_ready':self._selection_ready(),
            'active_tcp':self.active_tcp.as_dict(), 'builtin_tcps':[profile.as_dict() for profile in self.builtin_tcps],
            'speed_scales':dict(self.selection.speed_scales),'dpad_scale':self.gp['dpad_scale'],
            'joint_limits_rad':{'lower':self.model.lower.tolist(),'upper':self.model.upper.tolist()},
            'servo_switched':self.servo_switched,
            'session':self.session,'input_age_s':None if not self.input_seen else now-self.input_seen,
            'input_error':self.input_error,'device':None if self.input is None else self.input.guid,
            'device_name':self.device_name,'connection_type':self.connection_type,'input_source':self.input_source,
            'generation':None if self.input is None else self.input.generation,
            'stop_generation_required':self.stop_generation_required,
            'input_lb':bool(self.input and self.input.lb),'input_b':bool(self.input and self.input.b),
            'input_home':bool(self.input and self.input.home),
            'home_speed_scale':HOME_SPEED_SCALE, 'home_plan_id':self.home_plan_id,
            'home_hold_progress':min(1., max(0., (now-self.home_hold_started)/HOME_HOLD_SECONDS))
                if self.home_hold_started is not None else 0.,
            'input_axes':None if self.input is None else [float(v) for v in self.input.axes],
            'input_dpad':None if self.input is None else [int(v) for v in self.input.dpad],
            'control_state':self.control.state,'neutral_seen':self.control.neutral_seen,
            'link_verified':bool(self.input and self.input.link_verified),
            'mapping_verified':bool(self.input and self.input.mapping_verified),
            'guard_state':self.guard_state,'stop_confirmed':bool(self.guard_status.get('stop_confirmed',False)),
            'joint_bound_limited':bool(self.guard_status.get('joint_bound_limited',False) or self.bound_scale < .999),
            'bound_velocity_scale':self.bound_scale,
            'speed_limits':{'linear_m_s':self.gp['linear_speed_max'], 'angular_rad_s':self.gp['angular_speed_max'],
                            'joint_rad_s':float(self.config['joint_speed']), 'joint_acceleration_rad_s2':float(self.config['joint_acceleration'])},
            'input_filter_time_constant_s':self.gp['input_filter_time_constant_s'],
            'requested_tcp_velocity':list(self.requested_tcp_velocity),
            'filtered_tcp_velocity':list(self.filtered_tcp_velocity),
            'requested_joint_velocity':list(self.requested_joint_velocity),
            'filtered_joint_velocity':list(self.filtered_joint_velocity),
            'speed_scale':self.speed_scale,'feedback':None}
        motion = self.calibration_return
        if motion is not None:
            data['calibration_return'] = {'request_id': motion.request_id, 'state': motion.state,
                                          'message': motion.message}
        try:
            q=self.feedback.get(self.config['feedback_timeout']); pose=self.model.pose(q)
            from scipy.spatial.transform import Rotation
            data['feedback']={'xyz_m':pose[:3].tolist(),'rpy_rad':Rotation.from_quat(pose[3:]).as_euler('xyz').tolist(),
                'joints_rad':q.tolist(),'source_stamp':self.feedback.stamp,'age_s':now-self.feedback.received}
        except ValueError: data['feedback_error']='反馈中断 / 停稳未知'
        self.status_pub.publish(String(data=json.dumps(data,ensure_ascii=False,allow_nan=False)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=GamepadBackend()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node._begin_stop('WAITING','后端退出，正在请求独立看门狗停止')
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
