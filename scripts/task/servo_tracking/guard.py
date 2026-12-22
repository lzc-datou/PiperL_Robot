"""Independent watchdog for joint plans and continuous MIT or MoveJ tracking."""
import json
import os
import time
from copy import copy
import signal
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String, Float64, Float64MultiArray, UInt64
from piper_servo_tracking.msg import GamepadInput
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit_msgs.msg import ServoStatus
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from .cartesian_control import TRACKING_MODES
from .core import vector, JOINTS, FreshJoints, RobotModel, gamepad_sample_time, gamepad_stop_buttons, load_config, validate_trajectory, validate_arm_mode, joint_speed_limits, HARDWARE_JOINT_SPEED_LIMITS
from .joint_motion import (JointMotion, JOINT_STATES, JOINT_FORWARD_STATES, HomeCanceled,
                           POINT_RETURNS, CALIBRATION_RETURN_LEASE_S, GAMEPAD_JOINT_PURPOSES)
from .stop_observer import StopObserver
from .clearance import connector_probe
from .joint_velocity import movej_position, BoundedVelocityFilter, JointVelocityFilter, MitBrake, MIT_EXPIRY_S


def servo_warning(code):
    label = {-1: '指令无效', 1: '接近奇异位形减速', 2: '奇异位形暂停', 3: '离开奇异位形减速',
             4: '接近碰撞减速', 5: '碰撞停止', 6: '关节边界暂停'}.get(code, '未知保护状态')
    return f'Servo {code} {label}'


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def terminal_joint_velocity(msg, config):
    """Extract the endpoint reference from a trajectory already checked by Guard."""
    last = msg.points[-1]
    limits = joint_speed_limits(config)
    if len(last.velocities):
        velocity = np.asarray(last.velocities, dtype=float)
        if velocity.shape != (6,) or not np.isfinite(velocity).all():
            raise ValueError(f'轨迹末点速度字段无效：{last.velocities}')
        allowed = np.minimum(1.05*limits, HARDWARE_JOINT_SPEED_LIMITS)
    elif len(msg.points) > 1:
        previous = msg.points[-2]
        dt = stamp_seconds(last.time_from_start)-stamp_seconds(previous.time_from_start)
        if dt <= 0.:
            raise ValueError('轨迹末段时间间隔无效')
        velocity = (np.asarray(last.positions)-np.asarray(previous.positions))/dt
        allowed = np.minimum(1.2*limits, HARDWARE_JOINT_SPEED_LIMITS)
    else:
        # One position has no derivative. Request a smooth stop until the
        # next verified sample; never extrapolate from an unrelated packet.
        return np.zeros(6)
    ratio = np.abs(velocity)/allowed
    if not np.isfinite(ratio).all() or np.any(ratio > 1.+1e-12):
        i = int(np.argmax(ratio))
        raise ValueError(f'轨迹末端速度越限 J{i+1}：{velocity[i]:.4f} rad/s，上限 {allowed[i]:.4f}')
    return velocity/max(1., float(np.max(abs(velocity)/limits)))


PREPARING_STATES = ('takeover', 'pausing', 'syncing', 'resetting', 'prepared', 'opening')
ACTIVE_STATES = PREPARING_STATES + ('running', 'paused', 'holding') + JOINT_STATES


def service_result(future):
    try:
        response = future.result()
        return bool(response.success), getattr(response, 'message', '')
    except Exception as exc:
        return False, str(exc)


def check_movej_endpoint(node):
    """A logger also subscribes to this topic. Count the official driver separately."""
    topic = 'control/joint_states'
    peers = node.get_subscriptions_info_by_topic(topic)
    drivers = [peer for peer in peers if peer.node_name == 'agx_arm_ctrl_single_node'
               and peer.node_namespace == node.get_namespace()]
    if (len(drivers) != 1 or node.driver_output.get_subscription_count() < 1
            or node.count_publishers(topic) != 1 or node.count_publishers('control/mit_reference')):
        raise ValueError('MoveJ 位置通道未独占或官方驱动未连接')


class Guard(Node):
    def __init__(self):
        super().__init__('servo_guard')
        self.declare_parameter('config_file', '')
        self.declare_parameter('control_config_file', '')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('mode', 'sim')
        self.visual_mode = self.declare_parameter('visual_mode', False).value
        self.visit_mode = self.declare_parameter('visit_mode', False).value
        self.visit_preview = self.declare_parameter('visit_preview', False).value
        self.declare_parameter('gamepad_mode', False)
        self.declare_parameter('gamepad_input_timeout_s', .20)
        self.declare_parameter('gamepad_gui_timeout_s', .30)
        self.declare_parameter('gamepad_deadzone', .08)
        self.declare_parameter('require_verified_gamepad_link', True)
        self.declare_parameter('require_verified_gamepad_mapping', True)
        self.declare_parameter('gamepad_stop_settle_window_s', .30)
        self.declare_parameter('gamepad_stop_joint_span_rad', .003)
        self.config = load_config(self.get_parameter('config_file').value,
                                  self.get_parameter('control_config_file').value)
        self.model = RobotModel(self.get_parameter('robot_description').value)
        self.real = self.get_parameter('mode').value == 'real'
        jerk = self.config['control']['joint_jerk_limit']
        self.mit_only = self.declare_parameter('mit_only', False).value
        if self.mit_only and not (self.real and self.visual_mode and not self.visit_mode and jerk):
            raise ValueError('独占 MIT 仅用于实机视觉跟踪')
        self.movej = self.config['control']['joint_command_mode'] == 'movej_tracking'
        if self.movej and (not self.visual_mode or self.visit_mode or self.mit_only or self.config['fast_mode']):
            raise ValueError('MoveJ 跟踪需要独占视觉位置通道')
        self.mit_hold_seed = None
        kind = self.declare_parameter('visual_joint_filter', 'boxcar').value
        if kind not in ('boxcar', 'bounded') or (kind == 'bounded' and
                (not self.visual_mode or self.visit_mode or not jerk)):
            raise ValueError('关节速度滤波配置无效')
        factory = BoundedVelocityFilter if kind == 'bounded' else JointVelocityFilter
        self.velocity_filter = factory(self.config['joint_acceleration'], jerk) if jerk else None
        if self.velocity_filter:
            if not self.movej:
                self.velocity_out = self.create_publisher(JointState, 'control/mit_reference', 1)
            elif not self.real:
                self.velocity_out = self.create_publisher(JointState, 'control/movej_reference', 1)
            if self.real and not self.movej:
                self.create_subscription(String, 'control/mit_reference_fault', self.velocity_fault, 1)
            self.velocity_position = None
            self.velocity_stamp = None
        self.gamepad_mode = bool(self.get_parameter('gamepad_mode').value)
        self.connector = connector_probe(self) if not (self.real or self.visual_mode or self.gamepad_mode) else None
        self.gamepad_input_timeout = float(self.get_parameter('gamepad_input_timeout_s').value)
        self.gamepad_gui_timeout = float(self.get_parameter('gamepad_gui_timeout_s').value)
        self.gamepad_deadzone = float(self.get_parameter('gamepad_deadzone').value)
        self.require_verified_gamepad_link = bool(self.get_parameter('require_verified_gamepad_link').value)
        self.require_verified_gamepad_mapping = bool(self.get_parameter('require_verified_gamepad_mapping').value)
        self.gamepad_input = None
        self.gamepad_received = 0.
        self.gamepad_identity = None
        self.gamepad_sequence = -1
        self.gamepad_error = '等待手柄输入' if self.gamepad_mode else ''
        self.gui_heartbeat = 0.
        self.feedback, self.commanded = FreshJoints(), FreshJoints()
        self.state, self.reason = 'idle', '待启动'
        self.pause_cause = ''
        self.heartbeat = self.last_trajectory = 0.
        self.epoch = 0
        self.visual_open_deadline = 0.
        self.visual_open_joints = None
        self.stage_time = self.stable_since = 0.
        self.stable_q = None
        self.sync_source_stamps = None
        self.sync_samples = 0
        self.diagnostics = {}
        self.closed = not self.real
        self.closing = None
        self.stop_future = None
        self.hold_pending = False
        self.stop_observer = StopObserver(
            float(self.get_parameter('gamepad_stop_settle_window_s').value) if self.gamepad_mode else self.config['hold_settle_time'],
            float(self.get_parameter('gamepad_stop_joint_span_rad').value) if self.gamepad_mode else self.config['hold_joint_stability'])
        self.stop_requested_at = 0.
        self.stop_generation = 0
        self.stop_has_been_requested = False
        self.stop_settled = False
        self.stop_confirmed = False
        self.stop_hold_required = False
        self.servo_code = self.stop_servo_code = None
        self.servo_received = 0.
        self.last_forwarded = None
        self.last_visual_knot = self.bound_reference = None
        self.last_forwarded_time = 0.
        self.action_active = False
        self.output = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
        self.trajectory_tail = (self.create_publisher(JointState, 'guard/trajectory_tail', 1)
                                if self.visual_mode or self.gamepad_mode else None)
        self.servo_joint_states = (self.create_publisher(JointState, 'guard/servo_joint_states', 1)
                                   if (self.visual_mode or self.gamepad_mode) and self.real else None)
        # Direct tracking and interpolated joint plans share one position publisher.
        self.driver_output = (self.create_publisher(JointState, 'control/joint_states', 1)
                              if self.real and not self.mit_only else None)
        self.status = self.create_publisher(String, 'guard/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, 'feedback/joint_states' if self.real else 'commanded_joint_states', self.on_feedback, 10)
        self.create_subscription(JointState, 'commanded_joint_states', self.on_commanded, 1)
        if self.velocity_filter:
            self.velocity_topic = 'servo/movej_velocity' if self.movej else 'servo/mit_velocity'
            self.create_subscription(Float64MultiArray, self.velocity_topic, self.on_servo_velocity, 1)
        else:
            self.create_subscription(JointTrajectory, 'servo/trajectory', self.on_trajectory, 1)
        self.create_subscription(Float64, 'backend/heartbeat', self.on_heartbeat, 1)
        if self.gamepad_mode:
            self.calibration_return_lease = (0, 0.)
            self.create_subscription(GamepadInput, 'gamepad/input', self.on_gamepad_input, 10)
            self.create_subscription(Float64, 'gamepad/ui_heartbeat', self.on_gamepad_ui_heartbeat, 1)
            self.create_subscription(UInt64, 'gamepad/calibration_return_heartbeat', self.on_calibration_return_heartbeat, 1)
        self.create_subscription(ServoStatus, 'servo_node/status', self.on_servo, 1)
        self.cancel_action = self.create_client(CancelGoal, 'arm_controller/follow_joint_trajectory/_action/cancel_goal')
        self.create_subscription(GoalStatusArray, 'arm_controller/follow_joint_trajectory/_action/status',
                                 self.on_action_status, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.real:
            for kind in ('motor', 'arm'):
                self.create_subscription(DiagnosticArray, f'feedback/{kind}_status',
                                         lambda msg, k=kind: self.on_diagnostic(k, msg), 1)
        self.gate = self.create_client(SetBool, 'control_enable') if self.real else None
        self.hold = self.create_client(Trigger, 'hold_position') if self.real else None
        self.mit_abort = self.create_client(Trigger, 'control/mit_abort') if self.real and self.velocity_filter and not self.movej else None
        self.pause_servo = self.create_client(SetBool, 'servo_node/pause_servo')
        self.joint = JointMotion(self)
        self.handover = None
        if self.real and self.movej:
            from scripts.task.visual_servo.movej_handover import MoveJHandover
            from scripts.tools.gamepad_control.panel_link import VISUAL_SESSION
            self.handover = MoveJHandover(self, StopObserver(self.config['hold_settle_time'],
                                                          self.config['hold_joint_stability']),
                                          os.environ.get(VISUAL_SESSION))
        if self.visual_mode:
            from piper_servo_tracking.srv import VisionMotion
            self.create_service(VisionMotion, 'guard/vision_motion', self.vision_motion)
        self.create_service(SetBool, 'guard/enable', self.enable)
        self.create_service(Trigger, 'guard/hold', self.hold_service)
        self.create_timer(.02, self.tick)
        self.create_timer(.1, self.publish_status)

    def on_heartbeat(self, msg):
        if -0.5 <= time.time()-msg.data < .3:
            self.heartbeat = time.monotonic()

    def on_gamepad_ui_heartbeat(self, msg):
        if -0.5 <= time.time()-msg.data < self.gamepad_gui_timeout:
            self.gui_heartbeat = time.monotonic()

    def on_calibration_return_heartbeat(self, msg):
        if msg.data:
            self.calibration_return_lease = (int(msg.data), time.monotonic())

    def calibration_return_authority(self, request_id):
        owner, stamp = self.calibration_return_lease
        if not request_id or request_id != owner or time.monotonic()-stamp > CALIBRATION_RETURN_LEASE_S:
            raise HomeCanceled('记录点回位许可已撤销')

    def on_gamepad_input(self, msg):
        now = time.monotonic()
        try:
            axes = np.asarray(msg.axes, dtype=float)
            if (not msg.guid or int(msg.generation) < 1 or len(msg.axes) != 4 or len(msg.dpad) != 4 or
                    not np.isfinite(axes).all() or np.any(axes < -1.001) or np.any(axes > 1.001) or
                    any(v not in (0, 1) for v in msg.dpad)):
                raise ValueError('手柄输入格式或数值无效')
            identity = (msg.guid, int(msg.generation))
            if self.gamepad_identity is not None and identity != self.gamepad_identity:
                self.gamepad_identity = identity
                self.gamepad_sequence = -1
                self.gamepad_input = None
                self.gamepad_received = 0.
                self.gamepad_error = '手柄连接代数变化；等待新鲜输入'
                if self.state in ACTIVE_STATES:
                    self.stop(self.gamepad_error, fault=True)
                return
            if self.gamepad_identity is None:
                self.gamepad_identity = identity
            if int(msg.sequence) <= self.gamepad_sequence:
                raise ValueError('手柄输入序号重复或倒退')
            if not msg.connected:
                raise ValueError('手柄设备已断开')
            if self.real and ((self.require_verified_gamepad_link and not msg.link_verified) or
                              (self.require_verified_gamepad_mapping and not msg.mapping_verified) or msg.source == 'fixture'):
                raise ValueError('该连接方式/轴映射尚未通过实机验证')
            observed = gamepad_sample_time(msg.header.stamp, now, self.gamepad_input_timeout)
            lb, b = gamepad_stop_buttons(msg, self.gamepad_sequence)
            if (lb, b) != (msg.lb, msg.b):
                msg = copy(msg)
                msg.lb, msg.b = lb, b
            self.gamepad_sequence = int(msg.sequence)
            self.gamepad_input, self.gamepad_received, self.gamepad_error = msg, observed, ''
            if self.state in PREPARING_STATES + ('running',):
                if msg.b:
                    self.stop('手柄 B 停止', paused=True, pause_cause='gamepad_b')
                elif not msg.lb:
                    self.stop('已松开 LB，停止运动', paused=True, pause_cause='gamepad_lb_released')
            elif self.state in JOINT_STATES and self.joint.purpose in GAMEPAD_JOINT_PURPOSES:
                calibration = self.joint.purpose in POINT_RETURNS
                stick_active = any(msg.dpad) or any(abs(v) > self.gamepad_deadzone for v in msg.axes)
                buttons_changed = (msg.lb or msg.home) if calibration else (not msg.lb or not msg.home)
                if msg.b:
                    self.stop('手柄 B 停止', paused=True, pause_cause='gamepad_b')
                elif stick_active or buttons_changed:
                    # Revoke in the input callback, before a queued planner or
                    # gate-open reply can advance this action's epoch.
                    reason = ('检测到手柄操作，已取消记录点回位' if calibration else
                              '回零已取消，请松开 LB/Y 并回中')
                    self.stop(reason,
                              paused=True, pause_cause='gamepad_home_canceled')
        except (ValueError, TypeError) as exc:
            self.gamepad_input = None
            self.gamepad_received = 0.
            self.gamepad_error = str(exc)
            if self.state in ACTIVE_STATES:
                self.stop(self.gamepad_error, fault=True)

    def gamepad_authority(self, require_lb=True, require_home=False, calibration_return_id=None):
        if not self.gamepad_mode:
            return
        msg = self.gamepad_input
        if msg is None or time.monotonic()-self.gamepad_received > self.gamepad_input_timeout:
            raise ValueError('手柄输入租约已过期：'+(self.gamepad_error or '输入超时'))
        if self.real and ((self.require_verified_gamepad_link and not msg.link_verified) or
                          (self.require_verified_gamepad_mapping and not msg.mapping_verified) or msg.source == 'fixture'):
            raise ValueError('该连接方式/轴映射尚未通过实机验证')
        if time.monotonic()-self.gui_heartbeat > self.gamepad_gui_timeout:
            raise ValueError('Qt 界面心跳超时')
        joint = getattr(self, 'joint', None)
        purpose = joint.purpose if joint is not None and self.state in JOINT_STATES else ''
        if msg.b:
            raise HomeCanceled('手柄 B 停止')
        if purpose in POINT_RETURNS:
            calibration_return_id = joint.target_revision
        if calibration_return_id is not None:
            self.calibration_return_authority(calibration_return_id)
            if msg.lb or msg.home or any(msg.dpad) or any(abs(v) > self.gamepad_deadzone for v in msg.axes):
                raise HomeCanceled('检测到手柄操作，已取消记录点回位')
        else:
            homing = require_home or purpose == 'home'
            if require_lb and not msg.lb:
                if homing:
                    raise HomeCanceled('LB 已松开，回零许可撤销')
                raise ValueError('LB 使能已撤销')
            if homing and (not msg.home or any(abs(v) > self.gamepad_deadzone for v in msg.axes) or any(msg.dpad)):
                raise HomeCanceled('Y 已松开或输入未回中，回零许可撤销')
        if self.count_publishers('gamepad/input') != 1:
            raise ValueError('检测到多个手柄输入来源')

    def on_action_status(self, msg):
        joint = getattr(self, 'joint', None)
        if joint is not None:
            joint.observe_status(msg)
        self.action_active = any(s.status in (1, 2, 3) and
                                 (joint is None or not joint.owns_action(s.goal_info.goal_id))
                                 for s in msg.status_list)
        if self.action_active:
            if self.cancel_action.service_is_ready():
                self.cancel_action.call_async(CancelGoal.Request())
            if self.state in ACTIVE_STATES:
                self.stop('检测到其他轨迹任务', fault=True)

    def on_servo(self, msg):
        if msg.code and msg.code != getattr(self, 'servo_code', None) and getattr(self, 'connector', None):
            self.get_logger().warning(servo_warning(msg.code) + '：' + msg.message)
        self.servo_code, self.servo_received = int(msg.code), time.monotonic()
        if self.state in JOINT_STATES:
            # Servo is deliberately paused; its stale Cartesian status cannot
            # authorize or invalidate the independently validated joint action.
            return
        if self.state == 'running' and msg.code == 6 and self.gamepad_mode:
            # Native JointJog has already halted the infeasible request.
            # Keep validating its bounded trajectories so reverse input can
            # retreat while LB/feedback/ownership watchdogs remain active.
            return
        if self.state == 'running' and msg.code in (2, 6):
            # Code 2 cannot be produced by the configured native JOINT_JOG
            # path. Fail closed if an unexpected Cartesian mode is selected;
            # never reinterpret its halted output as an executable command.
            label = servo_warning(msg.code)
            if msg.code == 6 and getattr(self, 'visual_mode', False):
                # Latch evidence before stop() closes forwarding. The most recent
                # validated Servo endpoint may be ahead of measured hardware.
                self.bound_reference = (self.last_visual_knot if
                    self.servo_received-self.last_trajectory <= self.config['command_timeout'] else None)
            self.stop(label + '：' + msg.message, paused=True,
                      pause_cause='singularity' if msg.code == 2 else 'joint_bound')
        elif self.state in ACTIVE_STATES and msg.code in (-1, 5):
            self.stop(servo_warning(msg.code) + '：' + msg.message, fault=True)

    def on_diagnostic(self, kind, msg):
        stamp = stamp_seconds(msg.header.stamp)
        previous = self.diagnostics.get(kind)
        if previous is not None and stamp <= stamp_seconds(previous[1].header.stamp):
            return
        self.diagnostics[kind] = (time.monotonic(), msg)

    def health(self):
        try:
            q = self.feedback.get(self.config['feedback_timeout'])
            self.model.check_feedback(q, zero_tolerance=(
                self.config.get('zero_feedback_tolerance', 0.) if self.real else 0.))
        except ValueError as exc:
            if getattr(self, 'gamepad_mode', False):
                source = '实测反馈' if self.real else '仿真反馈'
                raise ValueError(f'{source}：{exc}') from exc
            raise
        if self.real:
            for kind in ('motor', 'arm'):
                if kind not in self.diagnostics:
                    raise ValueError('等待实机状态反馈')
                received, msg = self.diagnostics[kind]
                if time.monotonic()-received > 1.5 or not -.1 <= time.time()-stamp_seconds(msg.header.stamp) <= 1.5:
                    raise ValueError('实机诊断反馈超时')
                statuses = {s.name: s for s in msg.status}
                for name in JOINTS if kind == 'motor' else ['arm']:
                    s = statuses.get(name)
                    if s is None or s.level != s.OK:
                        raise ValueError(f'{name} 状态异常')
                    if kind == 'motor' and {v.key: v.value for v in s.values}.get('enabled') != 'true':
                        raise ValueError(f'{name} 电机使能反馈为 {s.message}，撤销运动许可')
                    if kind == 'arm':
                        values = {v.key: v.value for v in s.values}
                        validate_arm_mode(values)
                        if getattr(self, 'movej', False) and (values.get('ctrl_mode'), values.get('mode_feedback')) != ('1', '1'):
                            raise ValueError('需要已处于 CAN MoveJ，禁止跟踪时切换模式')
                        if getattr(self, 'mit_only', False) and (values.get('ctrl_mode') != '1'
                                                                or values.get('mode_feedback') != '6'):
                            raise ValueError('需要已处于 CAN MIT 的 PiPER-L，拒绝自动切换运动模式')
        return q

    def on_feedback(self, msg):
        previous = self.feedback.stamp
        previous_q = self.feedback.q
        self.feedback.update(msg.name, msg.position, stamp_seconds(msg.header.stamp))
        if self.feedback.stamp <= previous or self.feedback.error:
            return
        if (self.real and getattr(self, 'visual_mode', False) and not getattr(self, 'visit_mode', False)
                and self.config.get('control', {}).get('joint_command_mode') == 'mit_tracking'):
            self.model.observe_mit_zero_start(self.feedback.q, self.state, time.monotonic())
        if (self.real and getattr(self, 'velocity_filter', None) and self.state == 'running'
                and previous_q is not None):
            dt = self.feedback.stamp-previous
            travel = np.abs(self.feedback.q-previous_q)
            # Allow a complete extra feedback period for the SDK's CAN group
            # sampling skew. Implausible feedback must never seed another jog.
            if np.any(travel > HARDWARE_JOINT_SPEED_LIMITS*(dt+1./self.config['rate'])):
                self.stop('实测关节位置跳变，停止跟踪', fault=True)
                return
        if not self.stop_has_been_requested and self.servo_joint_states is None:
            return
        try:
            q = self.feedback.get(self.config['feedback_timeout'])
            if getattr(self, 'handover', None) is not None:
                self.handover.stationary.observe(self.feedback.stamp, time.monotonic(), q)
            if self.stop_has_been_requested:
                self.stop_observer.observe(self.feedback.stamp, time.monotonic(), q)
            if self.servo_joint_states is not None:
                reference = self.model.planning_joints(q, self.config.get('zero_feedback_tolerance', 0.))
                # Seed Servo with a legal model state at the tolerated J2/J3
                # zero edges. Keep raw measurements for health and stop checks.
                sample = JointState(header=msg.header, name=JOINTS, position=reference.tolist())
                indices = [msg.name.index(name) for name in JOINTS]
                if len(msg.velocity) == len(msg.name) and np.isfinite(msg.velocity).all():
                    velocity = [msg.velocity[index] for index in indices]
                    if reference[1] == self.model.lower[1] == 0.:
                        velocity[1] = max(0., velocity[1])
                    if reference[2] == self.model.upper[2] == 0.:
                        velocity[2] = min(0., velocity[2])
                    sample.velocity = velocity
                if len(msg.effort) == len(msg.name) and np.isfinite(msg.effort).all():
                    sample.effort = [msg.effort[index] for index in indices]
                self.servo_joint_states.publish(sample)
        except ValueError:
            pass

    def controller_alignment_reference(self, q):
        if (self.real and getattr(self, 'visual_mode', False)
                and self.config.get('control', {}).get('joint_command_mode') in TRACKING_MODES):
            return self.model.planning_joints(q, self.config['zero_feedback_tolerance'])
        return q

    def planning_start(self):
        raw = self.health()
        tolerance = self.config.get('zero_feedback_tolerance', 0.) if self.real else 0.
        reference = self.model.planning_joints(raw, zero_tolerance=tolerance)
        if np.any(reference != raw):
            self.get_logger().warning('零位边界规划参考规范化（非实测关节角）; ' + json.dumps({
                'raw_joints': raw.tolist(), 'planning_reference': reference.tolist(),
                'delta_rad': (reference-raw).tolist(), 'feedback_stamp': self.feedback.stamp,
                'feedback_source_age': time.time()-self.feedback.stamp,
                'feedback_received_age': time.monotonic()-self.feedback.received,
            }, ensure_ascii=False, allow_nan=False))
        return reference

    def jog_forward_permit(self):
        msg = self.gamepad_input
        if (msg is None or not msg.lb or msg.b or
                time.monotonic() - self.gamepad_received > self.gamepad_input_timeout):
            raise ValueError('手柄点动许可已撤销或过期')

    def on_commanded(self, msg):
        self.commanded.update(msg.name, msg.position, stamp_seconds(msg.header.stamp))
        if not self.real or self.state not in ('running',) + JOINT_FORWARD_STATES:
            return
        if getattr(self, 'mit_only', False):
            return
        if self.state == 'running' and getattr(self, 'velocity_filter', None):
            return  # forward_velocity owns tracking. Never echo the mock into the driver.
        source = ''
        try:
            actual = self.health()
            source = '控制器插值指令：'
            q = self.commanded.get(self.config['feedback_timeout'])
            try:
                self.model.check_joints(q)
            except ValueError:
                joint = getattr(self, 'joint', None)
                tolerance = float(self.config.get('zero_feedback_tolerance', 0.))
                if (self.last_forwarded is None and self.state == 'joint_executing'
                        and joint is not None and joint.startup_hold_window(time.monotonic())):
                    # JTC can publish the old internal raw-feedback hold before
                    # processing our strict plan's first knot. Never forward it.
                    self.model.check_feedback(q, zero_tolerance=tolerance)
                    if np.all(np.abs(q-actual) <= tolerance+1e-12):
                        return
                raise
            now = time.monotonic()
            if self.last_forwarded is not None:
                dt = min(now-self.last_forwarded_time, .05)
                limits = np.minimum(joint_speed_limits(self.config)*1.5, HARDWARE_JOINT_SPEED_LIMITS)
                if np.any(np.abs(q-self.last_forwarded) > limits * dt + .001):
                    raise ValueError('控制器关节指令跳变')
            elif np.any(np.abs(q - actual) > .01):
                raise ValueError('首帧控制器关节指令偏离实测位置')
            out = JointState()
            out.header.stamp = self.get_clock().now().to_msg()
            out.name, out.position = JOINTS, q.tolist()
            if self.state == 'running' and self.gamepad_mode:
                self.jog_forward_permit()
            self.driver_output.publish(out)
            self.last_forwarded, self.last_forwarded_time = q, now
        except ValueError as exc:
            self.stop((source if getattr(self, 'gamepad_mode', False) else '') + str(exc), fault=True)

    def velocity_fault(self, msg):
        reason = '速度驱动中止：' + msg.data
        if self.state != 'fault':
            self.stop(reason, fault=True)
        elif self.state == 'fault' and reason not in self.reason:
            # The Guard may observe lost permission before the driver fault arrives.
            self.reason += '；' + reason
            self.mit_fault_reason = self.reason

    def forward_velocity(self, msg, actual):
        # MoveIt already checked collisions, bounds, and the proposed joint motion.
        # A protective deceleration takes priority over continuous tracking.
        clearance = None
        if self.servo_code == 4 and not self.real and getattr(self, 'connector', None) is not None:
            clearance = self.connector.sample(actual)
        elif self.servo_code not in (None, 0):
            raise ValueError(servo_warning(self.servo_code) + '，撤销速度指令')
        movej = getattr(self, 'movej', False)
        if self.real and movej:
            check_movej_endpoint(self)
        elif self.real and (self.velocity_out.get_subscription_count() < 1 or
                          self.count_publishers('control/mit_reference') != 1):
            raise ValueError('MIT 速度通道未独占或驱动未连接')
        now = self.get_clock().now()
        stamp = now.nanoseconds
        first = self.velocity_stamp is None
        if first:
            self.velocity_origin_ns = stamp
        dt = 1./self.config['rate'] if first else (stamp-self.velocity_stamp)*1e-9
        target = terminal_joint_velocity(msg, self.config)
        if len(msg.points[-1].velocities) == 0:
            action = '使用末段位置差分' if len(msg.points) > 1 else '单点无导数，平滑减速'
            self.get_logger().info(f'Servo 末点未带速度，{action}，轨迹点数={len(msg.points)}',
                                   throttle_duration_sec=2.)
        if self.servo_code is None:
            target = np.zeros(6)
        elif clearance is not None:
            target = clearance.escape(target)
        elapsed = (stamp-self.velocity_origin_ns)*1e-9
        velocity = self.velocity_filter.update(elapsed, target, MIT_EXPIRY_S)
        if clearance is not None and (clearance.gradient @ velocity < -1e-10 or np.max(abs(velocity)) > .100001):
            raise ValueError('Servo 4 接近碰撞，当前速度无法安全退让，已停止')
        period = 1./self.config['rate']
        if first:
            self.previous_velocity = np.zeros(6)
            seed = self.mit_hold_seed if getattr(self, 'mit_only', False) else None
            if seed is not None:
                self.velocity_position = self.model.check_joints(seed)
                self.mit_hold_seed = None
            elif self.real:
                self.velocity_position = self.model.planning_joints(actual, self.config['zero_feedback_tolerance'])
            else:
                self.velocity_position = actual.copy()
        next_q = self.model.check_joints(self.velocity_position + .5*dt*(self.previous_velocity+velocity))
        error_limit = self.config['control']['mit_following_error_rad']
        # Position quantization is downstream of integration. Use the quantized
        # target in the braking envelope without losing sub-millidegree motion.
        command = movej_position(next_q, self.model.lower, self.model.upper) if movej else next_q
        if movej:
            self.model.check_joints(command)
            if first and self.real and np.max(abs(command-actual)) > .01:
                raise ValueError('MoveJ 首帧偏离实测关节位置')
        if np.max(abs(next_q-actual)) > error_limit or np.max(abs(command-actual)) > error_limit:
            raise ValueError('参考与实测关节跟随误差超限')
        brake = MitBrake(next_q, velocity, self.config['joint_acceleration'], self.config['control']['joint_jerk_limit'])
        final, _ = brake.sample(brake.duration)
        # Reserve both command expiry and the full stop, from the less favorable position.
        outward = np.where(velocity > 0, np.maximum(next_q, actual), np.minimum(next_q, actual))
        if movej:
            outward = np.where(velocity > 0, np.maximum(command, outward), np.minimum(command, outward))
        predicted = outward + MIT_EXPIRY_S*velocity + final-next_q
        excess = np.where(velocity > 0, predicted-self.model.upper, self.model.lower-predicted)
        crossed = np.flatnonzero((velocity != 0) & (excess > 0))
        if crossed.size:
            detail = ', '.join(f'J{i+1} q={outward[i]:.5f} rad v={velocity[i]:.4f} rad/s '
                               f'预计越界={np.rad2deg(excess[i]):.3f}°' for i in crossed)
            raise ValueError(f'速度制动距离到达关节边界，制动时间={brake.duration:.3f}s，{detail}')
        stamp_msg = now.to_msg()
        packet = JointState(name=JOINTS, position=command.tolist(), velocity=[] if movej else velocity.tolist())
        packet.header.stamp = stamp_msg
        # Feed the mock the exact positions sent to the selected execution endpoint.
        trajectory = JointTrajectory(joint_names=JOINTS, points=[
            JointTrajectoryPoint(positions=packet.position, time_from_start=Duration(seconds=period).to_msg())])
        # Match the MIT comparison clock and let JTC reject expired references.
        trajectory.header.stamp = stamp_msg
        self.output.publish(trajectory)
        if movej and self.real:
            self.driver_output.publish(packet)
        else:
            self.velocity_out.publish(packet)
        if getattr(self, 'visual_mode', False):
            self.last_visual_knot = command.tolist()
            sample = JointState(name=JOINTS, position=self.last_visual_knot, velocity=velocity.tolist())
            sample.header.stamp = (now + Duration(seconds=period)).to_msg()
            self.trajectory_tail.publish(sample)
        self.velocity_position, self.previous_velocity, self.velocity_stamp = next_q, velocity, stamp

    def on_servo_velocity(self, msg, info):
        if self.state != 'running':
            return
        try:
            now = self.get_clock().now()
            if not 0 <= now.nanoseconds - info.get('source_timestamp', 0) < 100_000_000:
                raise ValueError('MoveIt 速度样本过期')
            if self.count_publishers(self.velocity_topic) != 1:
                raise ValueError('MoveIt 速度来源冲突')
            velocity = vector(msg.data, 6)
            actual = self.health()
            trajectory = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(velocities=velocity.tolist())])
            self.forward_velocity(trajectory, actual)
            self.last_trajectory = time.monotonic()
        except ValueError as exc:
            self.stop(str(exc), fault=True)

    def on_trajectory(self, msg):
        if self.state != 'running':
            return
        gamepad = getattr(self, 'gamepad_mode', False)
        source = ''
        try:
            actual = self.health()
            source = 'Servo 轨迹目标：'
            validate_trajectory(msg, actual, self.model, self.config, time.time())
            visual = getattr(self, 'visual_mode', False)
            raw_msg = msg
            if getattr(self, 'velocity_filter', None):
                self.forward_velocity(msg, actual)
                self.last_trajectory = time.monotonic()
                return
            if visual:
                # The position controller interpolates these verified Servo
                # knots linearly. Cubic endpoint derivatives can overshoot the
                # J2/J3 hard zero when starting from rest. Preserve Servo's
                # original velocities for validation and execution feedback.
                msg = JointTrajectory(header=msg.header, joint_names=msg.joint_names, points=[
                    JointTrajectoryPoint(positions=p.positions, time_from_start=p.time_from_start)
                    for p in msg.points])
            if gamepad:
                self.jog_forward_permit()
            self.output.publish(msg)
            if visual:
                self.last_visual_knot = list(msg.points[-1].positions)
            if gamepad or (visual and len(msg.points) >= 2):
                tail = raw_msg.points[-1]
                velocity = np.zeros(len(JOINTS))
                if len(raw_msg.points) >= 2:
                    previous = raw_msg.points[-2]
                    dt = stamp_seconds(tail.time_from_start)-stamp_seconds(previous.time_from_start)
                    velocity = (np.asarray(tail.positions)-np.asarray(previous.positions))/dt
                if tail.velocities:
                    endpoint_velocity = np.asarray(tail.velocities)
                    velocity = np.where(np.abs(endpoint_velocity) > np.abs(velocity), endpoint_velocity, velocity)
                sample = JointState(name=JOINTS, position=tail.positions, velocity=velocity.tolist())
                sample.header.stamp = (Time.from_msg(raw_msg.header.stamp)+Duration.from_msg(tail.time_from_start)).to_msg()
                self.trajectory_tail.publish(sample)
            self.last_trajectory = time.monotonic()
        except ValueError as exc:
            self.stop((source if gamepad else '') + str(exc), fault=True)

    def controller_hold(self, q):
        brake = getattr(self, 'pending_brake', None)
        if brake is not None:
            self.pending_brake = None
            period = 1./self.config['rate']
            samples = np.arange(period, brake.duration+period, period)
            points = []
            for t in samples:
                position, velocity = brake.sample(t)
                points.append(JointTrajectoryPoint(positions=position.tolist(), velocities=velocity.tolist(),
                                                  time_from_start=Duration(seconds=t).to_msg()))
            if points:
                self.output.publish(JointTrajectory(joint_names=JOINTS, points=points))
                return
        reference = q
        if self.real:
            reference = self.model.planning_joints(q, self.config.get('zero_feedback_tolerance', 0.))
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        # Use linear interpolation for a correction onto the exact zero edge.
        point = JointTrajectoryPoint(positions=reference.tolist(),
                                     velocities=[] if np.any(reference != q) else [0.] * 6)
        point.time_from_start.nanosec = 20_000_000
        msg.points = [point]
        # Zero header means start immediately; this command bypasses Servo only to hold/reset.
        self.output.publish(msg)

    def condition_snapshot(self, q=None):
        """Compatibility logger for measured joints; it performs no κ calculation."""
        result = {'joints': None}
        try:
            q = self.feedback.get(self.config['feedback_timeout']) if q is None else q
            result['joints'] = [float(v) if np.isfinite(v) else None for v in q]
        except (ValueError, TypeError, AttributeError):
            pass
        return json.dumps(result, ensure_ascii=False, allow_nan=False)

    def request_pause(self):
        # A pause is safe even after stop; it never opens the real control gate.
        if self.pause_servo.service_is_ready():
            return self.pause_servo.call_async(SetBool.Request(data=True))
        return None

    def preparation_health(self, *, calibration_return_id=None):
        # Service replies may arrive between watchdog ticks; recheck authority
        # before any reply can advance toward opening the real command gate.
        q = self.health()
        Guard.check_sources(self, calibration_return_id=calibration_return_id)
        return q

    def check_sources(self, *, calibration_return_id=None):
        self.gamepad_authority(require_lb=True, calibration_return_id=calibration_return_id)
        # Kinematic velocity inversion is regularized before native JointJog;
        # this gate validates authority and feedback without a κ threshold.
        if getattr(self, 'joint', None) is not None and self.joint.has_unresolved_actions():
            raise ValueError('等待旧关节动作终态确认')
        if time.monotonic()-self.heartbeat > .4:
            raise ValueError('控制任务心跳超时')
        if self.action_active:
            raise ValueError('检测到其他轨迹任务')
        if self.count_publishers('arm_controller/joint_trajectory') != 1:
            raise ValueError('检测到其他轨迹控制来源')
        if self.real and self.count_publishers('control/joint_states') != (0 if getattr(self, 'mit_only', False) else 1):
            raise ValueError('检测到其他实机控制来源')
        if self.real and getattr(self, 'movej', False):
            check_movej_endpoint(self)
        if (self.gamepad_mode or getattr(self, 'visual_mode', False)) and self.count_publishers('servo_node/delta_joint_cmds') != 1:
            raise ValueError('检测到其他 Servo JointJog 输入来源')

    def stop(self, reason, fault=False, paused=False, holding=False, pause_cause=''):
        if getattr(self, 'mit_fault_reason', ''):
            # A backend stop acknowledgement must not turn a MIT fault into
            # idle or submit another position hold when telemetry recovers.
            return
        # A takeover already requested a single hold with the gate closed.
        # A timeout or cancellation must not issue a second position request.
        was_active = self.state in ACTIVE_STATES and self.state != 'takeover'
        if fault and self.real and getattr(self, 'velocity_filter', None) and not getattr(self, 'movej', False):
            self.mit_fault_reason = reason
            # Fault is latched for this session. Supersede even an in-flight ordinary hold.
            self.hold_pending = True
            self.stop_future = None
        if fault and self.gamepad_mode and self.state in JOINT_STATES:
            now = time.monotonic()
            def age(stamp):
                return round(now-stamp, 3) if stamp else None
            self.get_logger().warning('手柄关节运动中断 ' + json.dumps({
                'phase': self.state, 'stage_s': age(self.stage_time),
                'feedback_age_s': age(self.feedback.received),
                'feedback_source_age_s': round(time.time()-self.feedback.stamp, 3) if self.feedback.stamp else None,
                'input_age_s': age(self.gamepad_received), 'heartbeat_age_s': age(self.heartbeat),
            }, ensure_ascii=False))
        self.epoch += 1
        self.visual_open_deadline = 0.
        self.visual_open_joints = None
        self.state, self.reason = ('fault' if fault else 'paused' if paused else
                                   'holding' if holding else 'idle'), reason
        self.pause_cause = pause_cause if self.state == 'paused' else ''
        self.stop_requested_at = time.monotonic()
        self.stop_generation += 1
        self.stop_has_been_requested = True
        self.stop_settled = self.stop_confirmed = False
        self.stop_hold_required = bool(self.real and (was_active or self.hold_pending))
        self.stop_observer.reset()
        if getattr(self, 'joint', None) is not None:
            self.joint.invalidate()
        self.last_forwarded = None
        if getattr(self, 'velocity_filter', None):
            if self.velocity_stamp is not None:
                self.pending_brake = MitBrake(self.velocity_position, self.previous_velocity,
                                              self.config['joint_acceleration'], self.config['control']['joint_jerk_limit'])
            self.velocity_filter.reset()
            self.velocity_stamp = None
        # Preserve diagnostic evidence only. The live status must start
        # unknown again before a later session can forward any velocity.
        self.stop_servo_code = getattr(self, 'servo_code', None)
        self.servo_code = None
        self.stable_since, self.stable_q = 0., None
        self.get_logger().warning(f'停止跟踪 [{self.state}] {reason}; {self.condition_snapshot()}')
        self.request_pause()
        try:
            self.controller_hold(self.feedback.get(self.config['feedback_timeout']))
        except ValueError:
            # With stale real feedback, hold the mock at its own last position; never send it to hardware.
            try:
                self.controller_hold(self.commanded.get(self.config['feedback_timeout']))
            except ValueError:
                pass
        if self.real:
            self.closed = False
            if self.gate.service_is_ready():
                self.closing = self.gate.call_async(SetBool.Request(data=False))
            if was_active and not self.hold_pending:
                self.hold_pending = True
                self.stop_future = None
            if (self.hold_pending and self.stop_future is not None and self.stop_future.done()
                    and not service_result(self.stop_future)[0]):
                # A new explicit stop may retry a failed write after feedback recovers.
                self.stop_future = None
            stop_service = self.mit_abort if getattr(self, 'mit_fault_reason', '') else self.hold
            if self.hold_pending and self.stop_future is None and stop_service.service_is_ready():
                # Official service requests holding current measured joints. It is not a certified E-stop.
                self.stop_future = stop_service.call_async(Trigger.Request())

    def hold_service(self, request, response):
        """Latch a settled session with forwarding closed; only enable can resume."""
        try:
            if self.state != 'running':
                raise ValueError('仅跟踪运行中可进入到位保持')
            self.preparation_health()
            self.stop('已到位，保持中', holding=True)
            response.success, response.message = True, self.reason
        except ValueError as exc:
            response.success, response.message = False, str(exc)
            if self.state == 'running':
                self.stop(str(exc), fault=True)
        return response

    def vision_motion(self, req, response):
        # A visual hold can race with Servo's native joint-bound stop. Reuse
        # the in-progress stop, including its physical stop confirmation.
        if (not req.enable and req.stop_generation <= self.stop_generation and
                (self.state == 'holding' or
                 (self.state == 'paused' and self.pause_cause == 'joint_bound'))):
            response.success, response.message = True, self.reason
            return response
        if self.stop_generation != req.stop_generation:
            response.message = '停止编号已更新'
            response.retry = req.enable
            return response
        if req.enable:
            if self.state == 'fault':
                response.message = self.reason
                return response
            if req.commit:
                return self.open_visual(req, response)
            if self.state in ('takeover', 'pausing', 'syncing', 'resetting', 'prepared'):
                response.success, response.message = True, self.reason
                return response
            if self.stop_has_been_requested and not self.stop_confirmed:
                response.message = '等待实测停稳'
                response.retry = True
                return response
            return self.enable(SetBool.Request(data=True), response, visual_request=True)
        if self.state != 'fault':
            self.stop('视觉伺服请求保持', holding=True)
            response.success = True
        response.message = self.reason
        return response

    def open_visual(self, req, response):
        if self.state != 'prepared' or not self.closed or req.preparation_epoch != self.epoch:
            response.retry, response.message = True, '等待当前视觉准备完成'
            return response
        # The backend and Guard are launched on the same host. This deadline
        # belongs to the exposure and joint step checked after synchronization.
        now = time.monotonic()
        if not 0. < req.valid_until-now <= self.config['command_timeout']:
            response.retry, response.message = True, '视觉开门校验已过期'
            return response
        try:
            q = self.preparation_health()
            checked = np.asarray(req.checked_joints)
            if checked.shape != (6,) or not np.isfinite(checked).all() or np.max(np.abs(q-checked)) > .002:
                response.retry, response.message = True, '实测关节位置已变化，重新验证首段'
                return response
            if np.max(np.abs(self.commanded.get(self.config['feedback_timeout'])-self.controller_alignment_reference(q))) > .003:
                self.stop('控制器准备后关节位置变化，重新对齐', holding=True)
                response.retry, response.message = True, self.reason
                return response
            if time.monotonic() >= req.valid_until:
                response.retry, response.message = True, '视觉开门校验已过期'
                return response
            self.visual_open_deadline = req.valid_until
            self.visual_open_joints = checked.copy()
            self.open_gate(q)
            response.success, response.message = True, self.reason
        except (ValueError, RuntimeError) as exc:
            self.stop(str(exc), fault=True)
            response.message = self.reason
        return response

    def enable(self, req, response, visual_request=False):
        if not req.data:
            self.stop('已停止')
            response.success, response.message = True, self.reason
            return response
        try:
            if getattr(self, 'mit_fault_reason', ''):
                raise ValueError(self.mit_fault_reason)
            if getattr(self, 'visit_preview', False):
                raise ValueError('四板访问当前处于预览模式')
            if getattr(self, 'visual_mode', False) and not visual_request:
                raise ValueError('当前控制源为棋盘视觉任务')
            if self.gamepad_mode and self.stop_has_been_requested and not self.stop_confirmed:
                raise ValueError('等待新鲜实测关节反馈确认停稳')
            if self.state in PREPARING_STATES + ('running',) + JOINT_STATES:
                raise ValueError('跟踪已启动')
            if self.action_active:
                raise ValueError('等待其他轨迹任务取消')
            if time.monotonic()-self.heartbeat > .35:
                raise ValueError('控制任务未连接')
            if (not self.closed or (self.hold_pending and self.stop_future is None)
                    or (self.stop_future is not None and not self.stop_future.done())):
                raise ValueError('等待停止服务确认')
            if self.stop_future is not None and self.stop_future.done() and not service_result(self.stop_future)[0]:
                raise ValueError('实机保持服务失败，请检查驱动后重新启动任务')
            handover = getattr(self, 'handover', None)
            if handover and handover.enabling:
                raise ValueError('正在确认面板使能，确认后请重新开启跟踪')
            takeover = handover and visual_request and handover.required()
            if not takeover:
                actual = self.preparation_health()
            if self.output.get_subscription_count() != 1:
                raise ValueError(f'关节控制器未就绪：订阅数={self.output.get_subscription_count()}')
            if not self.pause_servo.service_is_ready():
                raise ValueError('Servo 暂停/重置服务不可用')
            if (self.real and getattr(self, 'velocity_filter', None) and not getattr(self, 'movej', False)
                    and not self.mit_abort.service_is_ready()):
                raise ValueError('MIT 故障中止服务未就绪')
            if self.real and (not self.gate.service_is_ready() or not self.hold.service_is_ready()):
                raise ValueError('实机停止/控制服务不可用')
            if takeover:
                handover.start()
                response.success, response.message = True, self.reason
                return response
            self.begin_alignment(actual)
            response.success, response.message = True, '正在准备'
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def begin_alignment(self, actual):
        if getattr(self, 'joint', None) is not None:
            self.joint.invalidate()
        self.epoch += 1
        self.stop_has_been_requested = False
        self.stop_settled = self.stop_confirmed = False
        self.stop_observer.reset()
        self.state, self.reason = 'pausing', '暂停 Servo 准备对齐'
        self.stage_time = time.monotonic()
        self.stable_since, self.stable_q = 0., None
        self.sync_source_stamps, self.sync_samples = None, 0
        self.get_logger().info('准备开启跟踪; ' + self.condition_snapshot(actual))
        future = self.pause_servo.call_async(SetBool.Request(data=True))
        future.add_done_callback(lambda f, e=self.epoch: self.paused_servo(f, e))

    def paused_servo(self, future, epoch):
        if epoch != self.epoch or self.state != 'pausing':
            return
        success, message = service_result(future)
        if not success:
            self.stop('Servo 暂停失败' + (': ' + message if message else ''), fault=True)
            return
        try:
            actual = self.preparation_health()
            self.controller_hold(actual)
            self.state, self.reason = 'syncing', '对齐控制器'
            self.stage_time = time.monotonic()
            self.stable_since, self.stable_q = 0., actual
            self.sync_source_stamps = (self.feedback.stamp, self.commanded.stamp)
            self.sync_samples = 0
        except ValueError as exc:
            self.stop(str(exc), fault=True)

    def reset_servo(self, future, epoch):
        if epoch != self.epoch or self.state != 'resetting':
            # The server may already have applied this old unpause request.
            # Reassert pause, and revoke any newer session rather than guessing its order.
            if self.state in PREPARING_STATES + ('running',) + JOINT_STATES:
                self.stop('Servo 重置响应已过期，请重新开启跟踪', fault=True)
            else:
                self.request_pause()
            return
        success, message = service_result(future)
        if not success:
            self.stop('Servo 重置失败' + (': ' + message if message else ''), fault=True)
            return
        try:
            q = self.preparation_health()
            if np.max(np.abs(self.commanded.get(self.config['feedback_timeout'])-self.controller_alignment_reference(q))) > .003:
                raise ValueError('Servo 重置期间关节位置变化，请重新开启跟踪')
            if getattr(self, 'visual_mode', False):
                if not self.closed:
                    raise ValueError('视觉准备期间控制门未确认关闭')
                self.state, self.reason = 'prepared', '已对齐，等待新鲜视觉首段验证'
                self.publish_status()
            else:
                self.open_gate(q)
        except ValueError as exc:
            self.stop(str(exc), fault=True)

    def open_gate(self, q):
        if self.real:
            if not self.closed or not self.gate.service_is_ready():
                raise ValueError('实机控制门未确认关闭')
            self.state, self.reason = 'opening', '开启控制门'
            self.stage_time = time.monotonic()
            self.closed = False
            opened = self.gate.call_async(SetBool.Request(data=True))
            opened.add_done_callback(lambda f, e=self.epoch: self.opened(f, e))
        else:
            self.enter_running(q)

    def enter_running(self, q=None):
        q = self.preparation_health()
        if self.commanded.q is not None:
            commanded = self.commanded.get(self.config['feedback_timeout'])
            if np.max(np.abs(commanded - self.controller_alignment_reference(q))) > .005:
                raise ValueError('开门后控制器未对齐真实关节')
        if getattr(self, 'visual_mode', False):
            if time.monotonic() >= self.visual_open_deadline:
                self.stop('视觉开门校验已过期', holding=True)
                return
            if np.max(np.abs(q-self.visual_open_joints)) > .002:
                self.stop('视觉开门期间实测关节位置变化', holding=True)
                return
        self.last_visual_knot = self.bound_reference = None
        self.servo_code = self.stop_servo_code = None
        self.state, self.reason = 'running', '跟踪已开启'
        self.last_trajectory = time.monotonic()
        # MoveIt Servo may not publish status while paused. Start its freshness
        # lease when the session opens, then require a real status within 0.5 s.
        self.servo_received = time.monotonic()
        self.get_logger().info('跟踪已开启; ' + self.condition_snapshot(q))
        if getattr(self, 'visual_mode', False):
            self.publish_status()

    def opened(self, future, epoch):
        if epoch != self.epoch or self.state != 'opening':
            if self.state in PREPARING_STATES + ('running',) + JOINT_STATES:
                self.stop('控制门响应已过期，请重新开启跟踪', fault=True)
            elif self.real:
                self.closed = False
                if self.gate.service_is_ready():
                    self.closing = self.gate.call_async(SetBool.Request(data=False))
            return
        success, message = service_result(future)
        if not success:
            self.stop('控制门开启失败' + (': ' + message if message else ''), fault=True)
            return
        try:
            if getattr(self, 'mit_only', False):
                try:
                    held = json.loads(message)['mit_hold_rad']
                    self.mit_hold_seed = None if held is None else vector(held, 6)
                except (TypeError, KeyError, ValueError, OverflowError) as exc:
                    raise ValueError('MIT 驱动未返回有效的保持参考') from exc
            self.enter_running()
        except ValueError as exc:
            self.stop(str(exc), fault=True)

    def tick(self):
        now = time.monotonic()
        handover = getattr(self, 'handover', None)
        if handover:
            handover.panel_tick(now)
            if self.state == 'takeover':
                handover.advance(now)
                return
        closed_states = ('idle', 'fault', 'paused', 'holding', 'joint_done', 'joint_finishing')
        if self.real and self.hold_pending and self.state in closed_states:
            stop_service = self.mit_abort if getattr(self, 'mit_fault_reason', '') else self.hold
            if self.stop_future is None and stop_service.service_is_ready():
                self.stop_future = stop_service.call_async(Trigger.Request())
            elif self.stop_future is not None and self.stop_future.done():
                success, message = service_result(self.stop_future)
                if success:
                    self.hold_pending = False
                else:
                    hold_error = '驱动保持失败：' + message
                    first_fault = getattr(self, 'mit_fault_reason', '')
                    if not first_fault:
                        self.reason = hold_error
                    elif hold_error not in self.reason:
                        self.reason += '；' + hold_error
                    if getattr(self, 'velocity_filter', None):
                        self.state = 'fault'
                        if not getattr(self, 'movej', False):
                            self.mit_fault_reason = self.reason
        if self.real and self.closing is not None and self.closing.done():
            try:
                self.closed = self.closing.result().success
            except Exception:
                self.closed = False
            self.closing = None
        if self.real and self.state in closed_states and not self.closed and self.closing is None:
            if self.gate.service_is_ready():
                self.closing = self.gate.call_async(SetBool.Request(data=False))
        if self.stop_has_been_requested:
            self.stop_settled = self.stop_observer.confirmed(now, self.config['feedback_timeout'])
            hold_done = (not self.stop_hold_required or
                         (not self.hold_pending and self.stop_future is not None and
                          self.stop_future.done() and self.stop_future.exception() is None))
            gate_done = not self.real or (self.closed and self.closing is None)
            self.stop_confirmed = bool(self.stop_settled and hold_done and gate_done)
        if (getattr(self, 'joint', None) is not None and self.joint.has_unresolved_actions()
                and self.state in closed_states):
            # A send-goal response can arrive after the first stop hold. Keep
            # replacing the mock trajectory until that old action is terminal.
            # Real forwarding stays closed throughout this retirement barrier.
            try:
                self.controller_hold(self.feedback.get(self.config['feedback_timeout']))
            except ValueError:
                pass
        if self.state not in ACTIVE_STATES:
            return
        try:
            if self.gamepad_mode and self.state in PREPARING_STATES + ('running',) + JOINT_STATES:
                sample = self.gamepad_input
                if sample is not None and sample.b:
                    self.stop('手柄 B 停止', paused=True, pause_cause='gamepad_b')
                    return
                calibration = self.state in JOINT_STATES and self.joint.purpose in POINT_RETURNS
                if sample is not None and not sample.lb and not calibration:
                    self.stop('已松开 LB，停止运动', paused=True,
                              pause_cause='gamepad_home_canceled'
                              if self.state in JOINT_STATES and self.joint.purpose in GAMEPAD_JOINT_PURPOSES
                              else 'gamepad_lb_released')
                    return
                self.gamepad_authority(require_lb=True)
            q = self.health()
            if now-self.heartbeat > .4:
                raise ValueError('控制任务心跳超时')
            if self.count_publishers('arm_controller/joint_trajectory') != 1:
                raise ValueError('检测到其他轨迹控制来源')
            if self.real and self.count_publishers('control/joint_states') != (0 if getattr(self, 'mit_only', False) else 1):
                raise ValueError('检测到其他实机控制来源')
            if (self.gamepad_mode or getattr(self, 'visual_mode', False)) and self.count_publishers('servo_node/delta_joint_cmds') != 1:
                raise ValueError('检测到其他 JointJog 输入来源')
            if self.state in JOINT_STATES:
                self.joint.tick(q, now)
                return
            if self.state in ('paused', 'holding', 'prepared'):
                # A valid Servo status must never restart a paused/held session.
                return
            if self.state in PREPARING_STATES:
                if (self.state == 'opening' and getattr(self, 'visual_mode', False) and
                        now >= self.visual_open_deadline):
                    self.stop('视觉开门校验已过期', holding=True)
                    return
                if now-self.stage_time > 3.:
                    raise ValueError('Servo 准备阶段超时：' + self.state)
                if self.state == 'syncing':
                    commanded = self.commanded.get(self.config['feedback_timeout'])
                    stamps = (self.feedback.stamp, self.commanded.stamp)
                    if not all(isinstance(stamp, (float, int)) and np.isfinite(stamp) and stamp > 0
                               for stamp in stamps):
                        raise ValueError('控制器同步反馈时间戳无效')
                    if np.max(np.abs(commanded-self.controller_alignment_reference(q))) > .003 or np.max(np.abs(q-self.stable_q)) > .002:
                        self.controller_hold(q)
                        self.stable_since, self.stable_q = 0., q
                        self.sync_source_stamps, self.sync_samples = stamps, 0
                    else:
                        previous = self.sync_source_stamps
                        if previous is None or all(new > old for new, old in zip(stamps, previous)):
                            self.sync_source_stamps = stamps
                            self.sync_samples += 1
                        if not self.stable_since:
                            self.stable_since = now
                        elif (self.sync_samples >= 2 and now-self.stable_since+1e-9 >=
                              self.config.get('controller_sync_settle_time', .08)):
                            if not self.pause_servo.service_is_ready():
                                raise ValueError('Servo 暂停/重置服务不可用')
                            # The official unpause service clears Servo's rolling window.
                            self.state, self.reason = 'resetting', '重置 Servo 状态'
                            self.stage_time = now
                            future = self.pause_servo.call_async(SetBool.Request(data=False))
                            future.add_done_callback(lambda f, e=self.epoch: self.reset_servo(f, e))
            elif now-self.last_trajectory > .35:
                raise ValueError('Servo 输出中断')
            elif now-self.servo_received > .5:
                raise ValueError('Servo 状态超时')
        except HomeCanceled as exc:
            self.stop(str(exc), paused=True, pause_cause='gamepad_home_canceled')
        except (ValueError, RuntimeError) as exc:
            self.stop(str(exc), fault=True)

    def _gamepad_drive(self):
        result = Guard.drive_snapshot(self)
        if result:
            result['exclusive'] = all(self.count_publishers(topic) == 1 for topic in (
                'gamepad/input', 'arm_controller/joint_trajectory', 'control/joint_states',
                'servo_node/delta_joint_cmds'))
        return result

    def drive_snapshot(self):
        # Independent snapshot for closed-gate handover. Do not weaken health().
        result = {}
        for kind, names in (('arm', ('arm',)), ('motor', JOINTS)):
            if kind not in self.diagnostics:
                return {}
            received, message = self.diagnostics[kind]
            stamp = stamp_seconds(message.header.stamp)
            if not 0 <= time.monotonic()-received <= .35 or not -.05 <= time.time()-stamp <= .35:
                return {}
            result[kind+'_stamp'] = stamp
            statuses = {item.name: item for item in message.status}
            if len(statuses) != len(message.status):
                return {}
            for name in names:
                item = statuses.get(name)
                if (item is None or item.level != item.OK or
                        not item.hardware_id.startswith(self.config['can_port'] + ':')):
                    return {}
                values = {v.key: v.value for v in item.values}
                if kind == 'arm':
                    for key in ('ctrl_mode', 'mode_feedback', 'teach_status', 'arm_status', 'err_status'):
                        result[key] = values.get(key)
                else:
                    if values.get('enabled') not in ('true', 'false'):
                        return {}
                    result['enabled'] = result.get('enabled', True) and values['enabled'] == 'true'
        return result

    def publish_status(self):
        status = {'state': self.state, 'reason': self.reason, 'epoch': self.epoch,
                  'servo_code': self.servo_code,
                  'stop_servo_code': getattr(self, 'stop_servo_code', None),
                  'pause_cause': getattr(self, 'pause_cause', '') if self.state == 'paused' else '',
                  'gate_closed': self.closed, 'mode': 'real' if self.real else 'sim',
                  'other_action_active': self.action_active,
                  'gamepad_mode': self.gamepad_mode,
                  'joint_bound_limited': bool(self.gamepad_mode and self.state == 'running' and self.servo_code == 6),
                  'input_age_s': None if not self.gamepad_received else time.monotonic()-self.gamepad_received,
                  'input_error': self.gamepad_error,
                  'stop_settled': self.stop_settled,
                  'stop_confirmed': self.stop_confirmed,
                  'stop_generation': self.stop_generation,
                  'stop_requested': self.stop_has_been_requested,
                  'stop_requested_at': self.stop_requested_at,
                  'stop_sample_count': len(self.stop_observer.samples)}
        status['visual_mode'] = bool(getattr(self, 'visual_mode', False))
        status.update(self.joint.status())
        if self.real and getattr(self, 'visit_mode', False):
            try:
                self.health()
                status['hardware_error'] = ''
            except ValueError as exc:
                status['hardware_error'] = str(exc)
        if self.gamepad_mode:
            if self.real:
                status['drive'] = self._gamepad_drive()
            frame = self.gamepad_input
            if self.real:
                status['handover_input'] = bool(frame and not frame.b and not any(frame.dpad)
                    and all(abs(v) <= self.gamepad_deadzone for v in frame.axes)
                    and time.monotonic()-self.gamepad_received <= self.gamepad_input_timeout
                    and time.monotonic()-self.gui_heartbeat <= self.gamepad_gui_timeout)
                status['input_home'] = bool(frame and frame.home)
            status['input_lb'] = bool(frame and frame.lb)
            status['input_generation'] = int(frame.generation) if frame else 0
            owner, stamp = self.calibration_return_lease
            status['calibration_return_lease_id'] = owner if time.monotonic()-stamp <= CALIBRATION_RETURN_LEASE_S else 0
        if getattr(self, 'visual_mode', False) and status['pause_cause'] == 'joint_bound':
            status['joint_bound_reference_rad'] = self.bound_reference
        if getattr(self, 'visual_mode', False) and self.state == 'running' and self.last_visual_knot is not None:
            status.update(servo_reference_rad=self.last_visual_knot, reference_received=self.last_trajectory)
        if getattr(self, 'velocity_filter', None):
            status.update(velocity_servo=True, velocity_settled=self.velocity_stamp is not None
                          and not np.any(self.previous_velocity))
        self.status.publish(String(data=json.dumps(status, ensure_ascii=False)))


def main():
    # Keep ROS alive long enough to send the final hold even on repeated launch signals.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Guard()
    exiting = False
    def request_exit(signum, frame):
        nonlocal exiting
        exiting = True
    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    try:
        while rclpy.ok() and not exiting:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node.handover:
            node.handover.close()
        if rclpy.ok():
            node.stop('任务退出')
            until = time.monotonic() + .5
            while rclpy.ok() and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
        node.destroy_node()
        node.joint.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
