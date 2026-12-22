"""Joint and Cartesian jogging around the selected TCP in base or tool axes."""
from collections import deque
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import secrets
import signal
import sys
import time
ROOT = os.environ.get('PIPERL_ROOT')
if ROOT and ROOT not in sys.path: sys.path.insert(0, ROOT)
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String, UInt64
from std_srvs.srv import Trigger, SetBool
from moveit_msgs.srv import ServoCommandType
from control_msgs.msg import JointJog
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import (GamepadTeachReturn, GamepadCalibrationReturn, PlanJointTarget, SelectGamepadControl,
                                      SelectGamepadTcp, SetGamepadStep, SelectGamepadFrame)
from .core import (JOINTS, SERVO_MAX_EXPECTED_LATENCY_S, FreshJoints, RobotModel, capped, load_config,
                   gamepad_sample_time, gamepad_stop_buttons, joint_speed_limits, vector)
from .jog_increment import IncrementSettings, JogIncrement
from .joint_motion import CALIBRATION_RETURN, TEACH_RETURN, PANEL_HOME, CALIBRATION_RETURN_LEASE_S
from scripts.tools.gamepad_control.panel_link import PanelLink, SESSION
from .stop_observer import StopObserver
from scripts.tools.gamepad_control.core import (
    CONTROL_MODE_LABELS, REFERENCE_FRAMES, SELECTABLE_AXES,
    InputFrame, InputGate, map_velocity, map_single_axis_velocity, map_cartesian_axis_velocity, input_is_neutral,
    ControlState, ControlSelection, VelocityIntentFilter, stop_confirmed_for_generation,
    home_input_neutral)
from scripts.tools.gamepad_control.motion import directional_joint_limit
from scripts.tools.gamepad_control.jog_constraints import JogPlanner, brake, queue_fraction
from .cartesian_jog import JogLimits, base_twist, cartesian_step, rotation_step
from scripts.tools.gamepad_control.jog_trace import JogTrace
from scripts.tools.gamepad_control.workframes import load_workframes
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
    purpose: str = CALIBRATION_RETURN
    speed_scale: float = HOME_SPEED_SCALE


@dataclass
class Takeover:
    future: object
    started: float
    guard_epoch: int
    phase: str
    jog: bool
    joints: tuple
    acknowledged: float = 0.


@dataclass
class CartesianJogState:
    last_update: float | None = None
    translating: bool = False
    turning: bool = False
    blocked: bool = False
    blocked_joint: int = 0
    line_origin: np.ndarray | None = None
    line_axis: np.ndarray | None = None
    translation_orientation: Rotation | None = None
    planner: JogPlanner = field(default_factory=JogPlanner)
    forecast: JogLimits = field(default_factory=JogLimits)
    increment: JogIncrement = field(default_factory=JogIncrement)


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
        self.cartesian_jog = CartesianJogState()
        self.assist_anchor = None
        self.requested_tcp_velocity = self.filtered_tcp_velocity = (0.,)*6
        self.requested_joint_velocity = self.filtered_joint_velocity = (0.,)*6
        self.bound_scale = 1.
        self.latched_bound = 0
        self.selection = ControlSelection(speed_scale=self.gp['default_speed_scale'])
        self.selection_observer = StopObserver(self.gp['stop_settle_window_s'], self.gp['stop_joint_span_rad'])
        self.robot_description = self.get_parameter('robot_description').value
        self.tcp_profiles_file = self.get_parameter('tcp_profiles_file').value
        self.workframes_file = Path(self.tcp_profiles_file).with_name('workframes.yaml')
        self.workframe = self.work_rotation = None
        self.step_settings = IncrementSettings()
        self.last_step = None
        self.builtin_tcps = builtin_tcp_profiles(self.config['tcp_offset'])
        self.active_tcp = self.builtin_tcps[-1]
        self.model = self._tcp_model(self.active_tcp)
        self.feedback = FreshJoints()
        self.measurements = deque(maxlen=8)
        self.interpolated, self.forwarded = FreshJoints(), FreshJoints()
        self.last_jog = (0.,)*6
        self.bound_direction = 0
        log_dir = os.environ.get('PIPERL_GAMEPAD_LOG_DIR') or (
            Path(ROOT or '.') / 'outputs/gamepad_control' / f'jog_{time.time_ns()}_{os.getpid()}')
        self.trace = JogTrace(log_dir, self.gp['control_rate_hz'], self.get_logger().warning)
        self.last_tick = None
        self.queued_motion = None
        self.input_gate = InputGate(self.gp['input_timeout_s'])
        self.control = ControlState(self.gp['neutral_dwell_s'], self.gp['deadzone'])
        self.input = None; self.input_seen = 0.; self.input_error = '等待手柄输入'
        self.input_stamp = 0.
        self.device_name=''; self.connection_type='unknown'; self.input_source=''
        self.ui_seen = 0.
        self.session = 0; self.epoch = 0; self.permit_future = None
        self.phase, self.reason = 'WAITING', '等待手柄与反馈'
        self.auto_wait = True
        self.b_held = False
        self.guard_state, self.guard_status = 'unknown', {}
        self.guard_seen=0.
        self.prepare_guard_epoch = -1
        self.prepare_rejection = ''
        self.prepare_started = 0.
        self.after_stop = 'ARMED'; self.stop_started = 0.; self.disable_future = None
        self.stop_generation_required = 0
        self.stop_reason = ''
        self.rearm_after = 0.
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
        self.takeover = self.panel = None
        if self.mode == 'real':
            self.hold_client = self.create_client(Trigger, 'hold_position')
            if os.environ.get(SESSION):
                self.panel = PanelLink(os.environ[SESSION])
                self.panel_heartbeat = self.create_publisher(UInt64, 'gamepad/calibration_return_heartbeat', 1)
        self.guard_client = self.create_client(SetBool, 'guard/enable')
        self.home_client = self.create_client(PlanJointTarget, 'guard/plan_joint_target')
        self.servo_switch = self.create_client(ServoCommandType, 'servo_node/switch_command_type')
        self.servo_switch_future = None
        self.servo_switched = False
        self.create_subscription(GamepadInput, 'gamepad/input', self.on_input, 10)
        self.create_subscription(JointState, 'feedback/joint_states' if self.mode == 'real' else 'commanded_joint_states', self.on_feedback, 10)
        if self.mode == 'real':
            self.create_subscription(JointState, 'commanded_joint_states', self.on_interpolated, 3)
            self.create_subscription(JointState, 'control/joint_states', self.on_forwarded, 3)
        self.create_subscription(JointState, 'guard/trajectory_tail', self.on_trajectory_tail, 1)
        self.create_subscription(String, 'guard/status', self.on_guard, 1)
        self.create_subscription(Float64, 'gamepad/ui_heartbeat', self.on_ui_heartbeat, 1)
        self.create_subscription(Float64, 'gamepad/speed_scale', self.on_speed, 1)
        self.create_subscription(UInt64, 'gamepad/calibration_return_heartbeat', self.on_calibration_return_heartbeat, 1)
        self.create_service(Trigger, 'gamepad/start', self.start_session)
        self.create_service(Trigger, 'gamepad/end', self.end_session)
        self.create_service(Trigger, 'gamepad/stop', self.stop_session)
        self.create_service(Trigger, 'gamepad/shutdown', self.shutdown_session)
        self.create_service(Trigger, 'gamepad/recover', self.recover_session)
        self.create_service(SelectGamepadControl, 'gamepad/select_control', self.select_control)
        self.create_service(SelectGamepadTcp, 'gamepad/select_tcp', self.select_tcp)
        self.create_service(SetBool, 'gamepad/use_tool_axes', self.select_reference_frame)
        self.create_service(SelectGamepadFrame, 'gamepad/select_frame', self.select_frame)
        self.create_service(SetGamepadStep, 'gamepad/set_step', self.set_step)
        self.create_service(GamepadTeachReturn, 'gamepad/teach_return', self.set_teach_return)
        self.create_service(GamepadCalibrationReturn, 'gamepad/calibration_return', self.set_calibration_return)
        self.create_timer(1./self.gp['control_rate_hz'], self.tick)
        self.create_timer(.1, self.publish_status)

    def on_feedback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        previous = self.feedback.stamp
        self.feedback.update(msg.name, msg.position, stamp)
        if self.feedback.stamp > previous and not self.feedback.error:
            self.selection_observer.observe(self.feedback.stamp, self.feedback.received, self.feedback.q)
            self.measurements.append((self.feedback.stamp, self.feedback.q))
            if self.mode == 'sim':
                self.on_interpolated(msg)

    def on_interpolated(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.interpolated.update(msg.name, msg.position, stamp)

    def on_forwarded(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.forwarded.update(msg.name, msg.position, stamp)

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
        if -0.5 <= time.time()-msg.data < self.gp['gui_timeout_s']:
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
        axis_label = axes[axis_index-1] if axes else REFERENCE_FRAMES[self.selection.reference_frame]
        self.reason = f'{CONTROL_MODE_LABELS[control_mode]} · {axis_label}。松开方向键并回中后重新按住 LB 使能'
        return True, self.reason

    def _reset_selection_motion(self):
        self.assist_anchor = None
        self.epoch += 1
        self.last_step = None
        self.cartesian_jog = CartesianJogState()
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

    def select_reference_frame(self, request, response):
        return self._set_frame('tool' if request.data else 'base', '', response)

    def select_frame(self, request, response):
        return self._set_frame(request.frame, request.workframe_name, response)

    def _set_frame(self, frame, name, response):
        if self.selection.control_mode == 'single_axis' or not self._selection_ready():
            response.message = '请在笛卡尔模式停稳、松键并回中后切换参考轴'
            return response
        if frame not in REFERENCE_FRAMES:
            response.message = '未知点动参考轴'
            return response
        profile = None
        if frame == 'work':
            try:
                profile = next((item for item in load_workframes(self.workframes_file) if item.name == name), None)
            except (OSError, ValueError) as exc:
                response.message = str(exc)
                return response
            if profile is None:
                response.message = '工件坐标系不存在，请刷新列表'
                return response
        if frame != self.selection.reference_frame or profile != self.workframe:
            self.workframe = profile
            self.work_rotation = profile.rotation() if profile else None
            self.selection.reference_frame = frame
            self.selection.revision += 1
            self._reset_selection_motion()
        response.success = True
        response.message = f'当前点动参考轴 · {profile.name if profile else REFERENCE_FRAMES[frame]}'
        self.publish_status()
        return response

    def set_step(self, request, response):
        if self.selection.control_mode != 'cartesian_axis' or not self._selection_ready():
            response.message = '请在笛卡尔单轴停稳、松键并回中后切换步长'
            return response
        try:
            settings = IncrementSettings(request.enabled, request.linear_m, request.angular_rad)
        except ValueError as exc:
            response.message = str(exc)
            return response
        if settings != self.step_settings:
            self.step_settings = settings
            self.selection.revision += 1
            self._reset_selection_motion()
        response.success = True
        response.message = '单轴步进' if settings.enabled else '连续点动'
        self.publish_status()
        return response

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
                self.reason = f'TCP 已切换到 {profile.name}。回中后重新按住 LB 使能'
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
        motion = self._active_calibration_return()
        if motion is None:
            return '回零'
        if motion.purpose == PANEL_HOME:
            return '面板回零'
        return '示教点回位' if motion.purpose == TEACH_RETURN else '标定回位'

    def _joint_move_resume_phase(self):
        motion = self._active_calibration_return()
        return motion.resume_phase if motion is not None else 'ARMED'

    def on_calibration_return_heartbeat(self, msg):
        motion = self._active_calibration_return()
        if motion is not None and motion.purpose != PANEL_HOME and msg.data == motion.request_id:
            motion.received = time.monotonic()

    def set_teach_return(self, request, response):
        return self._set_point_return(request, response, TEACH_RETURN)

    def set_calibration_return(self, request, response):
        return self._set_point_return(request, response, CALIBRATION_RETURN)

    def _set_point_return(self, request, response, purpose):
        response.success = False
        motion = self._active_calibration_return()
        if request.cancel:
            if motion is not None and purpose == motion.purpose and request.request_id == motion.request_id:
                self._begin_stop(motion.resume_phase, '已取消' + self._joint_move_label())
            response.success, response.message = True, '已处理取消回位请求'
        elif motion is not None:
            response.message = '已有待完成的回位请求'
        elif not request.request_id:
            response.message = '缺少回位请求标识'
        elif not self.servo_switched or not self._selection_ready() or not self.guard_status.get('can_plan'):
            response.message = '松开 LB/B/Y 并回中，等机械臂停稳和 Guard 就绪后再回位'
        else:
            try:
                speed = HOME_SPEED_SCALE
                if purpose == TEACH_RETURN:
                    if self.selection.control_mode != 'single_axis':
                        raise ValueError('请切换到单轴控制')
                    speed = float(request.speed_scale)
                    ControlSelection._validate_speed(speed)
                goal = self.model.check_joints(request.joints)
                self.calibration_return = CalibrationReturn(request.request_id, tuple(goal),
                                                            time.monotonic(), self.phase, purpose=purpose, speed_scale=speed)
                response.success, response.message = True, self.calibration_return.message
            except ValueError as exc:
                response.message = f'选中记录点不可用于关节规划：{exc}'
        self.publish_status()
        return response

    def on_guard(self, msg):
        previous_state, previous_epoch = self.guard_state, self.guard_status.get('epoch')
        try: self.guard_status = json.loads(msg.data)
        except (ValueError, TypeError): return
        self.guard_seen=time.monotonic()
        self.guard_state = self.guard_status.get('state','unknown')
        if self.guard_state != 'running':
            self.queued_motion = None
        if (self.guard_state == 'paused' and self.guard_status.get('pause_cause') == 'gamepad_b'
                and previous_epoch != self.guard_status.get('epoch')
                and self.phase in ('PREPARING','ACTIVE') + HOME_STATES):
            self._operator_stop('手柄 B 停止', guard_stopped=True)
        if self.phase in ('HOME_PLANNING', 'HOMING'):
            self._observe_home_status()
        guard_epoch = int(self.guard_status.get('epoch', -1))
        if (self.phase == 'ARMED' and self.guard_state == 'fault' and
                (previous_state != 'fault' or guard_epoch != previous_epoch)):
            self._begin_stop('LOCKED', str(self.guard_status.get('reason', 'Guard 故障')),
                             guard_already_stopped=True)
        if self.phase == 'PREPARING' and self.guard_state == 'running' and guard_epoch > self.prepare_guard_epoch:
            if self._current_permit():
                self.phase, self.reason = 'ACTIVE', '手柄已使能 · 松开 LB 停止'
            else:
                self._begin_stop('LOCKED','准备完成前许可已撤销')
        if self.phase == 'ACTIVE' and self.guard_state == 'running':
            self.reason = ('关节方向受限 · 可反向退回 · 松开 LB 停止'
                           if self.guard_status.get('joint_bound_limited') or self.bound_scale < .999 else
                           '手柄已使能 · 松开 LB 停止')
        stop_generation = int(self.guard_status.get('stop_generation', 0))
        stop_requested_at = float(self.guard_status.get('stop_requested_at', 0.))
        stop_is_current = (stop_generation >= self.stop_generation_required and
                           stop_requested_at >= self.stop_started-.10)
        if (self.phase == 'STOPPING' and stop_is_current and self.guard_state == 'fault'
                and self.after_stop in ('ARMED', 'HOME_ARMING')):
            self._begin_stop('LOCKED', str(self.guard_status.get('reason', 'Guard 故障')))
        if (self.phase == 'STOPPING' and self.guard_status.get('stop_confirmed') and stop_is_current
                and not self.guard_status.get('pending_joint_actions', 0)):
            if self.after_stop == 'ARMED':
                error = self._stop_resume_error(time.monotonic())
                if error:
                    self.after_stop, self.stop_reason = 'LOCKED', error
            self.phase, self.reason = self.after_stop, self.stop_reason or self.guard_status.get('reason','已停止')
            if self.phase == 'ARMED':
                self.rearm_after = self.guard_seen
            if self.phase == 'WAITING':
                self.control = ControlState(self.gp['neutral_dwell_s'], self.gp['deadzone'])
        if self.phase == 'STOP_UNKNOWN' and self.guard_status.get('stop_confirmed') and stop_is_current:
            self.phase, self.reason = 'LOCKED', '停止已确认；请检查后手动恢复'
        # A transient idle status can still be queued when the prepare service
        # has been accepted but its first pausing status has not arrived.  Do
        # not revoke that in-flight request; a rejected service is handled by
        # _prepared(), and idle after ACTIVE remains a hard stop.
        if ((self.phase == 'PREPARING' and guard_epoch != self.prepare_guard_epoch and
             self.guard_state in ('fault','paused','holding')) or
                (self.phase == 'ACTIVE' and self.guard_state in ('fault','paused','holding','idle'))):
            recoverable = self.guard_state == 'paused' and self.guard_status.get('pause_cause') == 'gamepad_lb_released'
            self._begin_stop('ARMED' if recoverable else 'LOCKED',
                             str(self.guard_status.get('reason','独立 Guard 已撤销执行许可')),
                             guard_already_stopped=self.guard_state in ('fault','paused','holding'))

    def _fresh_input(self):
        return (self.input is not None and self.input.connected and
                time.monotonic()-min(self.input_seen, self.input.received_at) <= self.gp['input_timeout_s'])

    def _healthy(self):
        return not self._feedback_error()

    def _feedback_error(self):
        try:
            self._checked_feedback()
            return ''
        except ValueError as exc:
            return str(exc) or '关节反馈无效'

    def _checked_feedback(self):
        q = self.feedback.get(self.config['feedback_timeout'])
        self.model.check_feedback(q, self.config.get('zero_feedback_tolerance', 0.) if self.mode == 'real' else 0.)
        return q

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
        self.input_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        motion = self._active_calibration_return()
        dpad_was_released = self._fresh_input() and not any(self.input.dpad)
        try:
            observed = gamepad_sample_time(msg.header.stamp, now, self.gp['input_timeout_s'])
            lb, b = gamepad_stop_buttons(msg, self.input_gate.sequence)
            frame = InputFrame(msg.guid, int(msg.generation), int(msg.sequence), observed,
                tuple(map(float, msg.axes)), tuple(map(int, msg.dpad)), lb, b,
                bool(msg.connected), bool(msg.link_verified), bool(msg.mapping_verified),
                home=bool(msg.home))
            if (self.phase == 'ARMED' and self.input is not None and
                    observed - self.input.received_at > self.gp['input_timeout_s']):
                self.control.clear_neutral()
                self._begin_stop('LOCKED', '手柄输入中断')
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
            if motion is not None or self.phase in ('ACTIVE','PREPARING','ARMED','TAKEOVER','ENABLING','STOPPING','STOP_UNKNOWN') + HOME_STATES:
                self._begin_stop('LOCKED', self.input_error)
            return
        if self.mode == 'real' and (msg.source == 'fixture' or not msg.link_verified or not msg.mapping_verified):
            if motion is not None or self.phase in ('ACTIVE','PREPARING','ARMED','TAKEOVER','ENABLING','STOPPING','STOP_UNKNOWN') + HOME_STATES:
                self._begin_stop('LOCKED','该输入链路未通过实机失联验证')
            return
        was_pressed = getattr(self, 'b_held', False)
        self.b_held = frame.b
        if frame.b:
            if not was_pressed:
                self._operator_stop('手柄 B 停止')
            return
        if self.phase in ('TAKEOVER', 'ENABLING'):
            if not self._handover_input():
                self._operator_stop('输入变化，取消接管或使能等待')
            return
        if self.phase == 'STOPPING' and self.after_stop == 'ARMED':
            self.control.observe_neutral(frame, frame.received_at)
            return
        if self.phase == 'ARMED' and frame.lb and frame.received_at <= self.rearm_after:
            # The LB sample can wait in DDS while the stop confirmation arrives.
            self.control.observe_neutral(frame, frame.received_at)
            self.reason = self.control.reason
            return
        if motion is not None:
            if not input_is_neutral(frame, self.gp['deadzone']):
                self._begin_stop(motion.resume_phase, '检测到手柄操作，已取消' + self._joint_move_label())
            return
        if self.phase in HOME_STATES or (self.phase == 'STOPPING' and self.after_stop == 'HOME_ARMING'):
            if not self._home_permit():
                self._begin_stop('ARMED', '回零已取消，请松开 LB/Y 并回中')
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
                    self.reason = '保持 Y 并按住 LB 使能 1 秒回零 · 速度 10%'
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
            self.control.update(frame, healthy=self._healthy(), now=frame.received_at)
            if self.control.state == 'LOCKED':
                try:
                    self._checked_feedback()
                    reason = self.control.reason
                except ValueError as exc:
                    reason = f'实测关节反馈异常 · {exc}'
                self._begin_stop('LOCKED', reason)
                return
            self.reason = self.control.reason
            if frame.lb and self.control.state == 'ACTIVE':
                self._begin_prepare()

    def _drive_ready(self, *, enabling=False):
        status = self.guard_status
        drive = status.get('drive', {})
        if (self._stop_resume_error(time.monotonic()) or not self.servo_switched or
                self.guard_state not in ('idle', 'paused', 'holding') or
                not status.get('gate_closed') or not status.get('can_plan') or
                status.get('pending_joint_actions') or status.get('other_action_active') or
                not drive.get('exclusive') or status.get('input_error') or
                status.get('input_generation') != self.input.generation or
                not status.get('handover_input') or status.get('input_home') != self.input.home or
                status.get('input_lb') != self.input.lb or
                not self.selection_observer.confirmed(time.monotonic(), self.config['feedback_timeout'])):
            raise ValueError('等待输入同步、停稳和控制门关闭，检查是否有其他任务')
        if (not all(-.05 <= time.time()-drive.get(key, 0.) <= .35 for key in ('arm_stamp','motor_stamp'))
                or drive.get('arm_status') != '0' or drive.get('err_status') != '0'
                or drive.get('teach_status') not in ('0','2','6') or
                drive.get('ctrl_mode') not in ('0','1','2')):
            raise ValueError('机械臂诊断过期、示教未结束或控制模式异常')
        if drive['ctrl_mode'] == '2' and (drive['teach_status'] != '2' or
                drive.get('mode_feedback') != '1' or self.config['fast_mode']):
            raise ValueError('仅支持已结束拖动示教的 2/2 状态和普通 MoveJ 配置')
        if not enabling and drive.get('enabled') is not True:
            raise ValueError('请先在面板确认机械臂使能')
        return drive

    def _handover_input(self):
        if self.phase == 'ENABLING':
            return self._fresh_input() and input_is_neutral(self.input, self.gp['deadzone'])
        if self.takeover.jog:
            return self._current_permit() and not self.input.home and home_input_neutral(
                self.input, self.gp['deadzone'])
        return self._home_permit()

    def _needs_takeover(self, *, jog):
        if self.mode != 'real' or self.guard_status.get('drive', {}).get('ctrl_mode') != '2':
            return False
        try:
            self._drive_ready()
            if jog and (self.input.home or not home_input_neutral(self.input, self.gp['deadzone'])):
                raise ValueError('拖动示教后请保持摇杆回中，按住 LB 使能')
            if not self.hold_client.service_is_ready():
                raise ValueError('当前位置保持服务未就绪')
            # Never call exit_teach_mode (zero moves, reset, enable). The
            # official hold closes forwarding and re-reads measured joints.
            joints = tuple(self._checked_feedback())
            future = self.hold_client.call_async(Trigger.Request())
            self.takeover = Takeover(future, time.monotonic(), self.guard_status['epoch'],
                                     self.phase, jog, joints)
            self.phase, self.reason = 'TAKEOVER', '保持当前位置，等待 CAN 模式反馈'
        except (ValueError, RuntimeError) as exc:
            self._operator_stop(str(exc))
            self.prepare_rejection = str(exc)
        return True

    def _takeover_tick(self, now):
        pending = self.takeover
        if self.phase != 'TAKEOVER':
            # A late service reply must never initiate the original motion.
            if pending.future.done():
                self.takeover = None
            elif self.phase in ('ARMED','WAITING'):
                self._begin_stop('LOCKED', '接管服务尚未返回')
            return
        try:
            if now-pending.started > 2.:
                raise ValueError('CAN 接管超时，未确认切换')
            drive = self._drive_ready()
            if (self.guard_status.get('epoch') != pending.guard_epoch or
                    np.max(np.abs(np.subtract(self._checked_feedback(), pending.joints))) >
                    self.gp['stop_joint_span_rad']):
                raise ValueError('接管期间关节位置或控制状态发生变化')
            motion = self._active_calibration_return()
            if (not self._handover_input() or (motion and (
                    now-motion.received > CALIBRATION_RETURN_LEASE_S or
                    self.guard_status.get('calibration_return_lease_id') != motion.request_id))):
                self._operator_stop('已取消接管')
                return
            if not pending.future.done():
                return
            if not pending.acknowledged:
                response = pending.future.result()
                if not response.success:
                    raise ValueError('当前位置保持失败：'+response.message)
                pending.acknowledged = time.time()
                return
            if (min(drive['arm_stamp'], drive['motor_stamp'], self.feedback.stamp) <= pending.acknowledged
                    or drive['ctrl_mode'] != '1' or drive['mode_feedback'] != '1'):
                return
        except Exception as exc:
            self._begin_stop('LOCKED', f'接管中止：{exc}')
            return
        self.takeover = None
        self.phase = pending.phase
        if pending.jog:
            self._begin_prepare()
        else:
            self._begin_home_plan(now)

    def _panel_tick(self, now):
        panel = self.panel
        try:
            action = panel.poll(now)
            if action:
                if (self.phase != 'ARMED' or not self._selection_ready() or
                        self.takeover or panel.seen <= self.rearm_after):
                    panel.finish('手柄忙或未就绪，请松开 LB/B/Y，回中停稳后重试')
                    return
                self._drive_ready(enabling=action == 'enable')
                if action == 'enable':
                    self.phase, self.reason = 'ENABLING', '等待六轴使能反馈'
                    self.control.clear_neutral()
                    self.enable_epoch = self.guard_status['epoch']
                    panel.grant_enable()
                else:
                    self.calibration_return = CalibrationReturn(
                        secrets.randbits(63) or 1, (0.,)*6, now, self.phase,
                        message='正在准备面板回零', purpose=PANEL_HOME, speed_scale=panel.speed/100.)
            if panel.action == 'enable':
                if self.phase != 'ENABLING':
                    panel.finish('使能等待已中止，请核实机械臂状态')
                    return
                drive = self._drive_ready(enabling=True)
                if (not self._handover_input() or now-panel.started > 2. or
                        self.guard_status.get('epoch') != self.enable_epoch):
                    raise ValueError('使能反馈未确认，请核实机械臂状态')
                if panel.sent_at and drive['enabled'] and min(
                        drive['arm_stamp'], drive['motor_stamp']) > panel.sent_at:
                    self.phase, self.reason = 'ARMED', '六轴使能已确认'
                    panel.finish('机械臂使能已确认 · 六轴反馈正常')
            elif panel.action == 'home':
                motion = self.calibration_return
                if not motion or motion.purpose != PANEL_HOME:
                    panel.finish('面板回零已撤销')
                elif motion.state in ('waiting','moving'):
                    if motion.state == 'waiting' and now-panel.started > 4.:
                        raise ValueError('面板回零准备超时')
                    motion.received = panel.seen
                    self.panel_heartbeat.publish(UInt64(data=motion.request_id))
                elif self.phase != 'STOPPING':
                    ok = motion.state == 'done' and self.phase == 'ARMED'
                    panel.finish('面板回零已到位并停稳' if ok else '回零中止或未确认：'+self.reason)
        except (ValueError, OSError, RuntimeError) as exc:
            reason = f'面板协同中止：{exc or "连接中断"}'
            motion = self._active_calibration_return()
            if self.phase == 'ENABLING':
                self._begin_stop('LOCKED', reason)
            elif motion and motion.purpose == PANEL_HOME:
                self._operator_stop(reason)
            panel.finish(reason)

    def _begin_prepare(self):
        if not self.servo_switched:
            self.reason = '等待 MoveIt Servo 切换至 JOINT_JOG'
            return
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
        if (not self.guard_status.get('input_lb') or
                self.guard_status.get('input_generation') != self.input.generation):
            self.reason = '等待独立看门狗确认 LB 使能'
            return
        if self._needs_takeover(jog=True):
            return
        self.prepare_rejection = ''
        self.phase, self.reason = 'PREPARING','正在同步控制器'
        self.prepare_guard_epoch = int(self.guard_status['epoch'])
        self.prepare_started = time.monotonic()
        self.last_step = None
        self.queued_motion = None
        self.measurements.clear()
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
            self.prepare_rejection = response.message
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
            self._operator_stop('手柄 B 停止')
        elif not self._home_permit():
            reason = f'检测到手柄操作，已取消{label}' if self._active_calibration_return() else '回零已取消'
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
        if self._needs_takeover(jog=False):
            return
        self.epoch += 1
        epoch = self.epoch
        self.phase, self.reason = 'HOME_PLANNING', f'正在规划{label}路径'
        self.home_requested_at = now
        self.home_guard_epoch = int(self.guard_status['epoch'])
        self.home_plan_id, self.home_guard_seen = '', False
        self._publish_zero()
        self.selection_observer.reset()
        if motion is not None:
            motion.state = 'moving'
        request = PlanJointTarget.Request(joints=list(motion.joints) if motion else [0.]*6,
            speed_scale=motion.speed_scale if motion else HOME_SPEED_SCALE, purpose=motion.purpose if motion else 'home',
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
        if (not self.home_guard_seen
                and int(self.guard_status.get('epoch', -1)) == getattr(self, 'home_guard_epoch', -1)
                and state in ('fault', 'paused', 'holding')):
            return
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
                self.guard_status.get('purpose') == (motion.purpose if motion else 'home') and
                int(self.guard_status.get('target_revision', -1)) == (motion.request_id if motion else self.epoch)):
            self.home_guard_seen = True
            if state == 'joint_done':
                # Normalize Guard back to idle and wait a new stop generation;
                # joint_done alone cannot authorize a new Jog session.
                if motion is not None:
                    motion.state, motion.message = 'done', '面板回零已到位' if motion.purpose == PANEL_HOME else '已到达选中记录点'
                    self._begin_stop(motion.resume_phase, motion.message)
                else:
                    self._begin_stop('ARMED', '已回零，请松开 LB/Y 并回中')
            elif state.startswith('joint_'):
                self.phase = 'HOMING' if state in ('joint_executing', 'joint_settling', 'joint_finishing') else 'HOME_PLANNING'
                reason = str(self.guard_status.get('reason', f'{label}处理中'))
                self.reason = reason if motion else reason+' · 请保持 LB + Y'
        elif self.home_guard_seen or (self.guard_status.get('plan_id') and state.startswith('joint_')):
            self._begin_stop('LOCKED', f'{label}计划身份发生变化，已撤销执行许可')

    def _operator_stop(self, reason, *, guard_stopped=False):
        # A stop never clears an existing fault or overrides teardown.
        if self.phase in ('LOCKED', 'STOP_UNKNOWN'):
            return
        if self.phase == 'STOPPING' and self.after_stop in ('LOCKED', 'WAITING'):
            return
        self.control.clear_neutral()
        destination = 'WAITING' if self.phase == 'WAITING' else 'ARMED'
        if self.guard_state == 'fault':
            destination = 'LOCKED'
        self._begin_stop(destination, reason, guard_already_stopped=guard_stopped)

    def _begin_stop(self, destination, reason, guard_already_stopped=False):
        self.prepare_rejection = ''
        if destination == 'LOCKED':
            self.control.clear_neutral()
        motion = self._active_calibration_return()
        if motion is not None and destination != 'HOME_ARMING':
            motion.state, motion.message = 'stopped', reason
        if self.phase == 'WAITING' and destination == 'WAITING' and motion is None:
            return
        if self.phase == 'LOCKED':
            generation = int(self.guard_status.get('stop_generation', 0))
            stopped_at = float(self.guard_status.get('stop_requested_at', 0.))
            if (self.guard_status.get('stop_confirmed') and
                    generation >= self.stop_generation_required and
                    stopped_at >= self.stop_started-.10):
                return
        if self.phase in ('STOPPING','STOP_UNKNOWN'):
            if self.after_stop == 'LOCKED':
                return
            if destination == 'LOCKED' and self.trace:
                self.trace.trigger(time.monotonic(), reason)
            if destination in ('LOCKED','WAITING') or (self.after_stop == 'HOME_ARMING' and destination == 'ARMED'):
                self.after_stop=destination
                self.reason=self.stop_reason=reason
                self.home_hold_started = None
            return
        if self.trace and (self.phase in ('PREPARING', 'ACTIVE') + HOME_STATES or destination == 'LOCKED'):
            self.trace.trigger(time.monotonic(), reason)
        self.epoch += 1
        self.phase, self.reason, self.after_stop = 'STOPPING', reason, destination
        if destination in ('ARMED', 'HOME_ARMING'):
            self.control.start()
            if destination == 'ARMED' and self._fresh_input():
                self.control.observe_neutral(self.input, time.monotonic())
        if self.cartesian_jog.increment.status:
            self.cartesian_jog.increment.release()
            self.last_step = self.cartesian_jog.increment
        self.queued_motion = None
        self.cartesian_jog = CartesianJogState()
        self.stop_reason = reason
        self.home_hold_started = None
        self.home_plan_id, self.home_guard_seen = '', False
        self.home_future = None
        self.stop_started = time.monotonic()
        if guard_already_stopped:
            # This stop generation may be older than one status period when
            # first received. Match its own timestamp throughout confirmation.
            requested_at = float(self.guard_status.get('stop_requested_at', 0.))
            if 0. < requested_at <= self.stop_started:
                self.stop_started = requested_at
        generation = int(self.guard_status.get('stop_generation', 0))
        self.stop_generation_required = generation if guard_already_stopped else generation+1
        self.get_logger().warning(f'手柄控制请求停止 [{destination}] {reason}')
        self._publish_zero()
        self.selection_observer.reset()
        self.disable_future = None if guard_already_stopped else self._request_guard(False)

    def _publish_zero(self):
        self.cartesian_jog.planner.reset()
        self.intent_filter.reset()
        self.requested_tcp_velocity = self.filtered_tcp_velocity = (0.,)*6
        self.requested_joint_velocity = self.filtered_joint_velocity = (0.,)*6
        self.bound_scale = 1.
        self.latched_bound = 0
        self.bound_direction = 0
        self.last_jog = (0.,)*6
        msg=JointJog(); msg.header.stamp=self.get_clock().now().to_msg()
        msg.joint_names=JOINTS; msg.velocities=[0.]*6
        msg.duration=.10
        self.jog_pub.publish(msg)

    def _previous_cartesian_velocity(self, tail, now, dt):
        # The last issued Jog can already be in Servo's queue while Guard still
        # reports an older knot. Advancing from that old velocity on every tick
        # would apply a single acceleration increment across multiple periods.
        issued = np.asarray(self.last_jog)
        if tail is None:
            return issued
        difference = issued - tail[1]
        lag = min(3. * dt, 2. * dt + max(0., now - tail[3]))
        allowance = self.velocity_config['joint_acceleration'] * lag
        ratio = min(1., allowance / max(1e-12, float(np.max(np.abs(difference)))))
        return tail[1] + ratio * difference

    def _limit_jog(self, q, velocity, now, *, coordinated=False):
        latency = SERVO_MAX_EXPECTED_LATENCY_S + self.gp['input_filter_time_constant_s'] + 1./self.gp['control_rate_hz']
        latched = getattr(self, 'latched_bound', 0)
        if latched:
            index = abs(latched) - 1
            outward = 1 if latched > 0 else -1
            distance = (self.model.upper[index]-q[index] if outward > 0 else q[index]-self.model.lower[index])
            roundoff = 64 * np.spacing(np.max(np.abs(velocity))) if coordinated else 0.
            if outward * velocity[index] > roundoff and distance <= self.config['joint_margin'] + np.deg2rad(.3):
                return (0.,) * 6, 0., latched
        return directional_joint_limit(q, velocity, self.model.lower, self.model.upper,
            self.config['joint_acceleration'], self.config['joint_margin'], latency,
            queued=self._queued_braking(now), coordinated=coordinated)

    def _cartesian_reference(self, q, tail, now, dt):
        if tail is None:
            return q
        # Servo publishes a rolling window and keeps a knot for its endpoint
        # derivative. Evaluate the Jacobian where the next Jog will take effect.
        lead = np.clip(time.time() + SERVO_MAX_EXPECTED_LATENCY_S - tail[2], 0., 3. * dt)
        issued = self._previous_cartesian_velocity(tail, now, dt)
        reference = tail[0] + .5 * lead * (tail[1] + issued)
        if np.any(reference < self.model.lower) or np.any(reference > self.model.upper):
            return tail[0]
        return reference

    def _filter_tcp_target(self, target, now):
        # A released or reversed channel must not carry the old filtered motion.
        self.intent_filter.value = tuple(old if old * new > 0. else 0.
                                         for old, new in zip(self.intent_filter.value, target))
        self.filtered_tcp_velocity = self.intent_filter.update(target, now)
        return self.filtered_tcp_velocity

    def _cartesian_velocity(self, q, now):
        started = time.perf_counter()
        single = self.selection.control_mode == 'cartesian_axis'
        if single:
            target = map_cartesian_axis_velocity(self.input, self.selection.cartesian_axis_index,
                self.speed_scale, self.gp['deadzone'], self.gp['linear_speed_max'],
                self.gp['angular_speed_max'], self.gp['response_exponent'])
        else:
            target = map_velocity(self.input, self.speed_scale,
                self.gp['deadzone'], self.gp['linear_speed_max'], self.gp['angular_speed_max'],
                response_exponent=self.gp['response_exponent'])
        rotation = self.cartesian_jog
        dt = 1. / self.config['rate']
        elapsed = dt if rotation.last_update is None else now - rotation.last_update
        rotation.forecast.acceleration_dt = min(dt, max(1e-6, elapsed))
        rotation.last_update = now
        # Separate hysteresis thresholds suppress stick cross-talk near the deadzone.
        lx, ly, rx, ry = self.input.axes
        linear_input = abs(ly) if single else max(abs(lx), abs(ly), abs(ry))
        angular_input = abs(ly) if single else max(abs(rx), int(any(self.input.dpad)))
        deadzone = self.gp['deadzone']
        translating = any(target[:3]) and linear_input > deadzone * (1. if rotation.translating else 1.25)
        turning = any(target[3:]) and angular_input > deadzone * (1. if rotation.turning else 1.25)
        if (not single and turning and abs(lx) <= deadzone and abs(ly) <= deadzone and
                not any(self.input.dpad) and target[5]):
            # Z and yaw share the right stick. Small vertical cross-talk on a
            # yaw stroke must not silently add unintended translation.
            yaw_fraction = abs(target[5]) / self.gp['angular_speed_max']
            z_fraction = abs(target[2]) / self.gp['linear_speed_max']
            if z_fraction <= yaw_fraction * (.04 if rotation.translating else .06):
                translating = False
        # A small yaw component of a predominantly linear stick request must
        # not prevent retreat through a singular wrist.
        translation_only = (translating and turning and
            np.linalg.norm(target[3:]) / self.gp['angular_speed_max'] <
            .15 * np.linalg.norm(target[:3]) / self.gp['linear_speed_max'] and
            self.model.condition_number(q) >= self.config['hard_stop_singularity_threshold'])
        if translation_only:
            turning = False
        rotation.translating, rotation.turning = translating, turning
        target = (target[:3] if translating else (0.,)*3) + (target[3:] if turning else (0.,)*3)
        if not translating and not turning:
            rotation.blocked = False
            rotation.blocked_joint = 0
            rotation.translation_orientation = rotation.line_origin = rotation.line_axis = None
            rotation.increment.release()
            rotation.forecast.constraint, rotation.forecast.limiting_joint = '', 0
            rotation.forecast.speed_fraction = 1.
            self._publish_zero()
            return None
        self.requested_tcp_velocity = target
        stepping = single and self.step_settings.enabled
        twist = self._filter_tcp_target(target, now)
        tail = self.queued_motion
        if tail is not None and now - tail[3] > self.config['command_timeout']:
            tail = None
        reference = self._cartesian_reference(q, tail, now, dt)
        poses = self.model.transforms(q if tail is None else [q, tail[0], reference])
        measured_pose, reference_pose = poses[0], poses[-1]
        admitted_pose = poses[1] if tail is not None else measured_pose
        policy = self.gp['cartesian_policy'] if translating and not turning and not stepping and not translation_only else 'strict'
        planner = rotation.planner
        if turning:
            self.assist_anchor = None
        if policy != 'strict' and getattr(self, 'assist_anchor', None) is None:
            self.assist_anchor = measured_pose[:3,:3].copy()
        planner.anchor = getattr(self, 'assist_anchor', None)
        axes = planner.anchor if policy != 'strict' else measured_pose[:3,:3]
        twist = base_twist(twist, axes, self.selection.reference_frame, self.work_rotation)
        if stepping:
            planner.reset()
            index = self.selection.cartesian_axis_index - 1
            source_axis = np.eye(3)[index % 3]
            world_axis = base_twist(np.r_[source_axis, source_axis], measured_pose[:3, :3],
                                    self.selection.reference_frame, self.work_rotation)[:3]
            twist = rotation.increment.limit(self.step_settings, index, np.sign(target[index]), world_axis,
                                              measured_pose, admitted_pose, self.feedback.stamp, twist, dt)
            if rotation.increment.status != '步进中' or not np.any(twist):
                return np.zeros(6)
        horizon = SERVO_MAX_EXPECTED_LATENCY_S + dt
        rotation.forecast.braking_s = 0.
        if tail is not None:
            rotation.forecast.braking_s = float(np.max(np.abs(tail[1])) / self.config['joint_acceleration'])
            horizon = max(horizon, tail[2] - time.time() + dt) + rotation.forecast.braking_s
        previous = self._previous_cartesian_velocity(tail, now, dt)
        rotation.forecast.bound_direction = 0
        rotation.forecast.constraint = ''
        rotation.forecast.limiting_joint = 0
        rotation.forecast.speed_fraction = 1.
        def limit_path(velocity):
            return self._limit_jog(q, velocity, now, coordinated=True)
        progress = 1.
        if turning and not translating:
            rotation.translation_orientation = rotation.line_origin = rotation.line_axis = None
            velocity, infeasible = rotation_step(self.model, reference, twist, previous,
                                                 self.velocity_config, rotation.forecast.acceleration_dt)
            if infeasible:
                rotation.forecast.constraint = '奇异方向受限'
                rotation.forecast.speed_fraction = 0.
        else:
            correction = np.zeros(6)
            speed = np.linalg.norm(twist[:3])
            if turning:
                rotation.translation_orientation = rotation.line_origin = rotation.line_axis = None
            elif speed:
                axis = twist[:3] / speed
                if rotation.translation_orientation is None:
                    rotation.translation_orientation = Rotation.from_matrix(measured_pose[:3, :3])
                if rotation.line_axis is None or abs(axis @ rotation.line_axis) < .999:
                    rotation.line_origin, rotation.line_axis = measured_pose[:3, 3].copy(), axis
                offset = rotation.line_origin - reference_pose[:3, 3]
                correction[:3] = capped(6. * (offset - axis * (axis @ offset)), .005)
                orientation = Rotation.from_matrix(reference_pose[:3, :3])
                if policy == 'tool_axis':
                    # Correct only the tilt. Do not spend the released roll twice.
                    normal = planner.anchor[:,2]
                    correction[3:] = 6.*np.cross(reference_pose[:3,2],normal)
                elif policy == 'strict':
                    correction[3:] = 6. * (rotation.translation_orientation * orientation.inv()).as_rotvec()
            if speed:
                axis = twist[:3] / speed
                lead = np.dot(reference_pose[:3, 3] - measured_pose[:3, 3], axis)
                progress = queue_fraction(twist, lead, horizon, dt)
                twist *= progress
                if progress == 0.:
                    rotation.forecast.constraint = '等待已发轨迹'
                    rotation.forecast.speed_fraction = 0.
                    rotation.blocked, rotation.blocked_joint = False, 0
                    planner.reset()
                    planner.info = dict(policy=policy, queue_fraction=0., remaining_twist=twist.tolist())
                    stopped = brake(previous,self.config['joint_acceleration']*rotation.forecast.acceleration_dt)
                    return np.asarray(limit_path(stopped)[0])
            velocity, infeasible = cartesian_step(self.model, reference, reference_pose, twist, correction,
                                                   dt, self.velocity_config, previous, rotation.forecast,
                                                   limit_velocity=limit_path if stepping else None,
                                                   orientation_target=rotation.translation_orientation if policy=='strict' else None)
        if not stepping:
            interval = rotation.forecast.acceleration_dt
            pre_qp_fraction = rotation.forecast.speed_fraction
            velocity = planner.solve(self.model, q, reference, np.asarray(velocity), previous, interval,
                                     self.velocity_config, self.gp, self._queued_braking(now), policy,
                                     rotation.forecast, self.speed_scale, latched=getattr(self,'latched_bound',0))
            elapsed = time.perf_counter()-started
            planner.info.update(queue_fraction=progress, remaining_twist=twist.tolist(),
                                solve_ms=round(elapsed*1000, 4))
            if planner.info.get('time_to_margin_s') is not None and translating and pre_qp_fraction > 0.:
                # Local tangent estimate at the pre-QP speed, not a swept-path certificate.
                linear_speed = np.linalg.norm(twist[:3])*pre_qp_fraction
                planner.info['distance_to_margin_mm'] = round(
                    float(1000*linear_speed*planner.info['time_to_margin_s']), 2)
            if elapsed > 1./self.gp['control_rate_hz']:
                velocity = brake(previous, self.velocity_config['joint_acceleration']*interval)
                planner.info.update(fallback='求解超时制动', relief_rad_s=0.)
                rotation.forecast.constraint = '求解超时制动'
                rotation.forecast.speed_fraction = 0.
            velocity, bound, joint = limit_path(velocity)
            velocity = np.asarray(velocity)
            if bound < 1.:
                rotation.forecast.constraint = '关节制动距离'
                rotation.forecast.speed_fraction *= bound
                rotation.forecast.bound_direction = joint
                rotation.forecast.limiting_joint = abs(joint)
            # A velocity transition may have zero *requested* progress while
            # still actively braking. Do not latch a joint until the path stops.
            if rotation.forecast.bound_direction and np.max(abs(velocity)) <= 1e-9:
                infeasible = True
            planner.acceleration = np.clip((velocity-previous)/interval,
                                           -self.config['joint_acceleration'], self.config['joint_acceleration'])
        elif turning and not translating:
            velocity, bound, joint = limit_path(velocity)
            velocity = np.asarray(velocity)
            if bound < 1.:
                rotation.forecast.constraint = '关节制动距离'
                rotation.forecast.speed_fraction = bound
                rotation.forecast.bound_direction = joint
                rotation.forecast.limiting_joint = abs(joint)
                infeasible = bound == 0.
        if translation_only and not infeasible and not rotation.forecast.constraint:
            rotation.forecast.constraint = '腕部奇异，仅执行平移'
        if infeasible and stepping:
            rotation.increment.status = '步进受限'
        rotation.blocked = infeasible
        rotation.blocked_joint = rotation.forecast.bound_direction if infeasible else 0
        return velocity

    def start_session(self, request, response):
        if self._active_calibration_return() is not None:
            response.success, response.message = False, self._joint_move_label() + '处理中'
            return response
        if self.phase != 'WAITING': response.success=False; response.message='当前已有会话或停止锁定'; return response
        if not self._fresh_input(): response.success=False; response.message='等待手柄连接和有效输入'; return response
        if not self.servo_switched: response.success=False; response.message='等待 MoveIt Servo 切换至 JOINT_JOG'; return response
        if error := self._feedback_error():
            response.success=False; response.message=error; return response
        self.auto_wait = False
        self.session += 1; self.control.start(); self.phase='ARMED'
        self.stop_reason = ''
        self.reason='请松开 LB 并让摇杆和方向键回中'
        response.success=True; response.message=self.reason; return response

    def end_session(self, request, response):
        self.auto_wait = False
        if self.phase == 'WAITING' and self._active_calibration_return() is None:
            response.success, response.message = True, '没有活动会话'
            return response
        self._begin_stop('WAITING','正在结束会话并确认停止')
        response.success=True; response.message=self.reason; return response

    def stop_session(self, request, response):
        self._operator_stop('已请求停止，等待实测停稳确认')
        response.success=True; response.message=self.reason; return response

    def shutdown_session(self, request, response):
        self.auto_wait = False
        if (self.phase not in ('STOPPING', 'STOP_UNKNOWN', 'LOCKED')
                or self.after_stop != 'LOCKED'
                or (self.phase == 'LOCKED' and not self.guard_status.get('stop_confirmed'))):
            self._begin_stop('LOCKED', '界面正在退出，等待实测停稳')
        response.success, response.message = True, self.reason
        return response

    def recover_session(self, request, response):
        frame=self.input
        if getattr(self, 'takeover', None):
            response.success=False; response.message='等待接管服务结束'; return response
        if self.phase not in ('LOCKED','STOP_UNKNOWN'):
            response.success=False; response.message='当前不是停止锁定状态'; return response
        if not self.servo_switched:
            response.success=False; response.message='等待 MoveIt Servo 切换至 JOINT_JOG'; return response
        if (not self.guard_seen or time.monotonic()-self.guard_seen > .35 or
                not stop_confirmed_for_generation(self.guard_status, self.stop_generation_required)):
            response.success=False; response.message='停止尚未得到新鲜实测反馈确认'; return response
        if error := self._feedback_error():
            response.success=False; response.message=error; return response
        if (not self._fresh_input() or frame is None or frame.b or
                not ControlState.neutral(frame, self.gp['deadzone'])):
            response.success=False; response.message='请松开 B/LB/Y 并让摇杆回中，确认手柄输入已更新'; return response
        if self.mode == 'real' and (not frame.link_verified or not frame.mapping_verified or self.input_source == 'fixture'):
            response.success=False; response.message='当前输入链路或映射未通过实机验证'; return response
        self.epoch += 1; self.control.start(); self.phase='ARMED'; self.reason='恢复完成，等待 LB 松开回中后重新按住 LB 使能'
        response.success=True; response.message=self.reason; return response

    def tick(self):
        start = time.monotonic()
        was_limited = self.cartesian_jog.blocked or self.bound_scale == 0.
        try:
            self._control_tick()
        finally:
            if self.trace:
                now = time.monotonic()
                if not was_limited and (self.cartesian_jog.blocked or self.bound_scale == 0.):
                    self.trace.trigger(now, '点动方向受限', {'joint': self.cartesian_jog.blocked_joint or self.bound_direction})
                sample = self._trace_sample(now)
                sample['tick_interval_s'] = None if self.last_tick is None else start - self.last_tick
                self.last_tick = start
                sample['control_cycle_s'] = time.monotonic() - start
                self.trace.sample(now, sample)

    def _trace_sample(self, now):
        def sample(stream):
            return None if stream.q is None else {
                'source_s': stream.stamp, 'received_s': stream.received,
                'q_rad': stream.q.tolist(), 'error': stream.error}
        rotation = self.cartesian_jog
        tail = self.queued_motion
        deadlines = ((self.input_seen, self.gp['input_timeout_s'], '手柄输入'),
                     (self.feedback.received, self.config['feedback_timeout'], '关节反馈'),
                     (self.guard_seen, .35, 'Guard 状态'), (self.ui_seen, self.gp['gui_timeout_s'], '界面心跳'))
        expired = sorted((stamp + timeout, name) for stamp, timeout, name in deadlines
                         if stamp and stamp + timeout < now)
        return {
            'monotonic_s': now, 'wall_s': time.time(), 'expired_sources': [name for _, name in expired],
            'state': self.phase, 'mode': self.selection.control_mode, 'frame': self.selection.reference_frame,
            'work_rotation': self.work_rotation.tolist() if self.selection.reference_frame == 'work' else None,
            'tcp': self.active_tcp.as_dict(),
            'reason': self.reason, 'session': self.session, 'epoch': self.epoch,
            'input_source_s': self.input_stamp, 'input_received_s': self.input_seen, 'input_error': self.input_error,
            'lb': bool(self.input and self.input.lb), 'b': bool(self.input and self.input.b),
            'home': bool(self.input and self.input.home), 'axes': self.input.axes if self.input else None,
            'dpad': self.input.dpad if self.input else None, 'speed_scale': self.speed_scale,
            'intent': self.requested_tcp_velocity, 'filtered_intent': self.filtered_tcp_velocity,
            'joint_intent': self.requested_joint_velocity, 'filtered_joint_intent': self.filtered_joint_velocity,
            'jog_rad_s': self.last_jog, 'measured': sample(self.feedback), 'interpolated': sample(self.interpolated),
            'forwarded': sample(self.forwarded),
            'tail': None if tail is None else {'q_rad': tail[0].tolist(), 'dq_rad_s': tail[1].tolist(),
                                               'source_s': tail[2], 'received_s': tail[3]},
            'planner': dict(rotation.planner.info), 'braking_s': rotation.forecast.braking_s,
            'limited': bool(rotation.blocked),
            'path_speed_fraction': rotation.forecast.speed_fraction, 'constraint': rotation.forecast.constraint,
            'speed_limiting_joint': rotation.forecast.limiting_joint,
            'joint_limit': rotation.blocked_joint or self.bound_direction, 'guard': self.guard_state,
            'guard_epoch': self.guard_status.get('epoch'), 'guard_received_s': self.guard_seen,
            'ui_received_s': self.ui_seen}

    def _control_tick(self):
        now=time.monotonic()
        self.heartbeat.publish(Float64(data=time.time()))
        if getattr(self, 'panel', None):
            self._panel_tick(now)
        if getattr(self, 'takeover', None):
            self._takeover_tick(now)
        if self.phase in ('TAKEOVER', 'ENABLING'):
            return
        motion = self._active_calibration_return()
        if motion is not None:
            if now-motion.received > CALIBRATION_RETURN_LEASE_S:
                self._begin_stop(motion.resume_phase, '回位窗口许可已撤销')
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
        if (self.phase == 'WAITING' and getattr(self, 'auto_wait', False) and
                self._selection_ready() and not self._stop_resume_error(now) and self.guard_state != 'fault'):
            # Software standby only. Motor enable remains an explicit panel action.
            self.start_session(None, Trigger.Response())
        if self.phase == 'ARMED':
            error = self._stop_resume_error(now)
            if error:
                self._begin_stop('LOCKED', error)
        if self.phase in ('PREPARING','ACTIVE'):
            if not self.guard_seen or now-self.guard_seen>.35: self._begin_stop('LOCKED','独立 guard 状态/心跳中断')
            elif (self.phase == 'PREPARING' and now-self.prepare_started > 3. and
                  self.guard_state in ('idle', 'fault', 'paused', 'holding')):
                self._begin_stop('LOCKED', 'Guard 在准备期限内未建立本次运动许可')
            elif self.guard_state!='running' and self.phase=='ACTIVE': self._begin_stop('LOCKED','guard 未处于 running 状态')
            elif not self._fresh_input(): self._begin_stop('LOCKED','手柄输入超过 200 ms 未更新')
            elif error := self._feedback_error(): self._begin_stop('LOCKED', error)
            elif not self.ui_seen or now-self.ui_seen>self.gp['gui_timeout_s']:
                self._begin_stop('LOCKED','Qt 界面心跳超时')
            elif self.input.b:
                self._operator_stop('手柄 B 停止')
            elif not self.input.lb:
                self._begin_stop('ARMED', 'LB 使能已撤销')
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
                    velocity = self._cartesian_velocity(q, now)
                    if velocity is None:
                        return
                    # A nominally stationary joint can carry SVD roundoff.
                    # Remove it from the actual Jog before directional braking.
                    roundoff = 64 * np.spacing(np.max(np.abs(velocity)))
                    velocity = np.where(np.abs(velocity) <= roundoff, 0., velocity)
                velocity, self.bound_scale, self.bound_direction = self._limit_jog(q, velocity, now)
                if self.bound_scale == 0. and self.selection.control_mode != 'single_axis':
                    self.cartesian_jog.blocked = True
                    self.cartesian_jog.blocked_joint = self.bound_direction
                boundary = self.bound_direction if self.bound_scale == 0. else self.cartesian_jog.blocked_joint
                if boundary:
                    self.latched_bound = boundary
                elif getattr(self, 'latched_bound', 0) and velocity[abs(self.latched_bound) - 1] != 0.:
                    self.latched_bound = 0
                self.last_jog = velocity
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
            'can_port':self.config['can_port'], 'published_wall_s':time.time(),
            'control_mode':self.selection.control_mode,'selected_joint':self.selection.joint_index,
            'selected_cartesian_axis':self.selection.cartesian_axis_index,
            'reference_frame':self.selection.reference_frame,
            'selection_revision':self.selection.revision,'selection_ready':self._selection_ready(),
            'active_tcp':self.active_tcp.as_dict(), 'builtin_tcps':[profile.as_dict() for profile in self.builtin_tcps],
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
            'permit_hint': self.control.reason, 'prepare_rejection': self.prepare_rejection,
            'last_stop_reason': self.stop_reason if self.phase == 'ARMED' else '',
            'link_verified':bool(self.input and self.input.link_verified),
            'mapping_verified':bool(self.input and self.input.mapping_verified),
            'guard_state':self.guard_state,'stop_confirmed':bool(self.guard_status.get('stop_confirmed',False)),
            'joint_bound_limited':bool(self.guard_status.get('joint_bound_limited',False) or self.bound_scale < .999),
            'bound_velocity_scale':self.bound_scale,
            'joint_limit_direction':self.cartesian_jog.blocked_joint or self.bound_direction,
            'cartesian_policy': self.gp['cartesian_policy'],
            'jog_planner': self.cartesian_jog.planner.info,
            'cartesian_direction_blocked':bool(self.cartesian_jog.blocked),
            'cartesian_speed_fraction':self.cartesian_jog.forecast.speed_fraction,
            'cartesian_constraint':self.cartesian_jog.forecast.constraint,
            'speed_limiting_joint':self.cartesian_jog.forecast.limiting_joint,
            'speed_limits':{'linear_m_s':self.gp['linear_speed_max'], 'angular_rad_s':self.gp['angular_speed_max'],
                            'joint_rad_s':float(self.config['joint_speed']), 'joint_acceleration_rad_s2':float(self.config['joint_acceleration'])},
            'input_filter_time_constant_s':self.gp['input_filter_time_constant_s'],
            'requested_tcp_velocity':list(self.requested_tcp_velocity),
            'filtered_tcp_velocity':list(self.filtered_tcp_velocity),
            'requested_joint_velocity':list(self.requested_joint_velocity),
            'filtered_joint_velocity':list(self.filtered_joint_velocity),
            'speed_scale':self.speed_scale,'feedback':None}
        data['workframe_name'] = self.workframe.name if self.workframe else ''
        data['step_settings'] = vars(self.step_settings)
        rotation = self.cartesian_jog
        step = rotation.increment if rotation.increment.status else self.last_step
        data['step'] = step.info() if step else None
        motion = self.calibration_return
        if motion is not None:
            data['calibration_return'] = {'request_id': motion.request_id, 'state': motion.state,
                                          'message': motion.message, 'purpose': motion.purpose, 'speed_scale': motion.speed_scale}
        try:
            q=self.feedback.get(self.config['feedback_timeout']); pose=self.model.pose(q)
            if step and step.status != '步进中':
                data['step'] = step.info(self.model.transforms(q)[0])
            if len(self.measurements) >= 2:
                stamp, old = self.measurements[0]
                interval = self.feedback.stamp - stamp
                if .015 <= interval <= .12:
                    first, last = self.model.transforms([old, q])
                    angular = Rotation.from_matrix(last[:3, :3] @ first[:3, :3].T).magnitude()
                    data['measured_tcp_speed'] = {
                        'linear_m_s': float(np.linalg.norm(last[:3, 3]-first[:3, 3])/interval),
                        'angular_rad_s': float(angular/interval)}
            data['feedback']={'xyz_m':pose[:3].tolist(),'rpy_rad':Rotation.from_quat(pose[3:]).as_euler('xyz').tolist(),
                'joints_rad':q.tolist(),'source_stamp':self.feedback.stamp,'age_s':now-self.feedback.received}
        except ValueError: data['feedback_error']='反馈中断 / 停稳未知'
        self.status_pub.publish(String(data=json.dumps(data,ensure_ascii=False,allow_nan=False)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GamepadBackend()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    exit_signal = None

    def request_exit(signum, frame):
        nonlocal exit_signal
        if exit_signal is None:
            exit_signal = signal.Signals(signum).name

    # The supervisor and ROS launch can both signal the process group.
    # Keep the stop request and pending evidence writes intact on either signal.
    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    try:
        while rclpy.ok() and exit_signal is None:
            executor.spin_once(timeout_sec=.05)
    finally:
        reason = '后端退出，正在请求独立看门狗停止'
        node.trace.trigger(time.monotonic(), reason, {'signal': exit_signal, 'state': node.phase})
        try:
            if rclpy.ok():
                node._begin_stop('WAITING', reason)
        finally:
            if node.panel:
                node.panel.close()
            node.trace.close()
            executor.remove_node(node)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__=='__main__': main()
