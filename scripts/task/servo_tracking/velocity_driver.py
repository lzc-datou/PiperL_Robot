"""Single CAN owner for position plans and guarded MIT tracking."""
import json
import time
from functools import wraps
import threading

import numpy as np
from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
from rclpy.clock import Clock, ClockType
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Empty, Trigger

from scripts.task.common.piper_l import send_mit_reference
from .joint_velocity import MitBrake
from .core import JOINTS, HARDWARE_JOINT_SPEED_LIMITS, MIT_ZERO_START_TOLERANCE, vector


def _serialized(callback):
    """Share CAN ownership with the stopped-reference heartbeat only."""
    @wraps(callback)
    def call(self, *args, **kwargs):
        lock = getattr(self, '_mit_lock', None)
        if lock is None:
            return callback(self, *args, **kwargs)
        with lock:
            return callback(self, *args, **kwargs)
    return call


class VelocityDriver(AgxArmRosNode):
    timeout = .10

    def start_hold_monitor(self):
        if not self.independent_hold:
            return
        self.hold_refreshes = 0
        self._mit_lock = threading.RLock()
        self._hold_exit = threading.Event()
        self._hold_thread = threading.Thread(target=self._hold_loop, name='mit-static-hold', daemon=True)
        self._hold_thread.start()

    def stop_hold_monitor(self):
        if getattr(self, '_hold_thread', None) is not None:
            self._hold_exit.set()
            self._hold_thread.join()
            self._hold_thread = None

    def _hold_loop(self):
        # No tracking or moving brake reference may be generated outside ROS.
        while not self._hold_exit.wait(.005):
            if self.brake is None:
                continue
            with self._mit_lock:
                if self._hold_exit.is_set():
                    return
                self._refresh_static_hold()

    def _refresh_static_hold(self):
        if (self.brake is None or self.reference is None or self.control_enabled
                or self.velocity_seen is not None or getattr(self, 'mit_fault_reason', '')
                or self.last_brake_tick < self.brake.duration or np.any(self.reference[1])):
            return
        # Only bridge a delayed executor after a completed zero-speed write.
        if self.last_brake_tick > 0. and time.monotonic()-self.brake_start-self.last_brake_tick >= .020:
            self._brake_tick()
            if self.brake is not None:
                self.hold_refreshes = getattr(self, 'hold_refreshes', 0) + 1

    def _setup_subscribers(self):
        self.independent_hold = self.declare_parameter('mit_static_hold_monitor', False).value
        self.mit_only = self.declare_parameter('mit_only', False).value
        if self.mit_only:
            # Mode is an entry condition, never select a new mode on a loaded arm.
            self.agx_arm.set_auto_set_motion_mode_enabled(False)
            if self.agx_arm.get_auto_set_motion_mode_enabled():
                raise RuntimeError('无法禁止 SDK 自动切换模式')
            self.get_logger().info('MIT 独占：不订阅位置命令，不自动切换模式')
        else:
            self.create_subscription(JointState, 'control/joint_states', self._joint_states_callback, 1)
        if not callable(getattr(self.agx_arm, 'move_mit', None)):
            raise RuntimeError('当前固件 SDK 未提供 move_mit')
        self.fault_pub = self.create_publisher(String, 'control/mit_reference_fault', 1)
        self.reference = self.brake = None
        self.kp, self.kd, self.lower, self.upper = [
            vector(self.declare_parameter('mit_'+key, [0.]*6).value, 6)
            for key in ('kp', 'kd', 'lower', 'upper')]
        if (np.any(self.kp <= 0) or np.any(self.kp > 500) or np.any(self.kd <= 0)
                or np.any(self.kd > 5) or np.any(self.lower >= self.upper)):
            raise ValueError('MIT 六轴增益或限位无效')
        self.acceleration = self.declare_parameter('mit_acceleration', 1.5).value
        self.jerk = self.declare_parameter('mit_jerk', 45.).value
        self.visual_zero_start = self.declare_parameter('visual_zero_start', False).value
        self.following_error = self.declare_parameter('mit_following_error_rad', .1).value
        if not all(np.isfinite(x) and x > 0 for x in (self.acceleration, self.jerk, self.following_error)):
            raise ValueError('MIT 制动参数无效')
        self.velocity_seen = None
        self.permit_stamp = self.last_stamp = 0.
        self.create_subscription(JointState, 'control/mit_reference', self.velocity_callback, 1)
        # The brake trajectory and watchdog share the monotonic time base.
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.01, self.velocity_watchdog, clock=self.watchdog_clock)

    def _setup_services(self):
        self.create_service(SetBool, 'enable_agx_arm', self._enable_callback)
        self.create_service(SetBool, 'control_enable', self._control_gate_callback)
        self.create_service(Empty, 'emergency_stop', self._emergency_stop_callback)
        self.create_service(Trigger, 'control/mit_abort', self._abort_callback)
        self.create_service(Trigger, 'hold_position', self._hold_position_callback)

    @_serialized
    def _enable_callback(self, request, response):
        if not request.data:
            self.control_enabled = False
            self.reference = self.brake = self.velocity_seen = None
        return super()._enable_callback(request, response)

    @_serialized
    def _emergency_stop_callback(self, request, response):
        if self.reference is not None or getattr(self, 'mit_only', False):
            self.velocity_fault('收到紧急停止请求')
        else:
            super()._emergency_stop_callback(request, response)
        return response

    def measured_position(self):
        sample = self.agx_arm.get_joint_angles()
        if sample is None or sample.hz <= 0 or not 0 <= time.time()-sample.timestamp < self.timeout:
            raise ValueError('MIT 六轴角度反馈过期')
        return vector(sample.msg, 6)

    def require_mit(self):
        status = self.agx_arm.get_arm_status()
        if status is None or not 0 <= time.time()-status.timestamp < self.timeout:
            raise ValueError('MIT 模式反馈缺失或过期')
        state = status.msg
        if (state.ctrl_mode != 1 or state.mode_feedback != self.agx_arm.ARM_STATUS.ModeFeedback.MOVE_MIT
                or state.arm_status != 0 or state.err_code):
            raise ValueError(f'要求已处于正常 CAN MIT，当前 ctrl_mode={state.ctrl_mode}，'
                             f'mode_feedback={state.mode_feedback}，arm_status={state.arm_status}，'
                             f'err_code={state.err_code}，禁止带载切换')
        if self.agx_arm.get_auto_set_motion_mode_enabled():
            raise ValueError('SDK 自动切换模式未关闭')

    def write_reference(self, q, v):
        if getattr(self, 'mit_only', False):
            self.require_mit()
        if np.any(q < self.lower) or np.any(q > self.upper):
            raise ValueError('MIT 位置参考超出关节限位')
        if np.max(abs(q-self.measured_position())) > self.following_error:
            raise ValueError('MIT 实测跟随误差超限')
        send_mit_reference(self.agx_arm, q, v, self.kp, self.kd)

    def begin_brake(self):
        if self.reference is None or self.brake is not None:
            return
        q, v = self.reference
        self.brake = MitBrake(q, v, self.acceleration, self.jerk)
        self.brake_start = time.monotonic()
        self.last_brake_tick = self.last_write_duration = 0.
        self.velocity_seen = None
        goal, _ = self.brake.sample(self.brake.duration)
        self.get_logger().info(f'MIT 同模式制动，停稳后锁存位置参考，预计终点(rad)={goal.tolist()}')

    def _abort_callback(self, request, response):
        self.velocity_fault('Guard 请求故障中止')
        response.success = self.mit_stop_sent
        response.message = '已提交阻尼急停请求' if response.success else '阻尼急停请求发送失败'
        return response

    @_serialized
    def velocity_fault(self, reason):
        if getattr(self, 'mit_stop_sent', False):
            return
        self.control_enabled = False
        self.mit_fault_reason = getattr(self, 'mit_fault_reason', '') or str(reason)
        self.mit_stop_sent = False
        self.velocity_seen = self.brake = self.reference = None
        try:
            self.agx_arm.electronic_emergency_stop()
            self.mit_stop_sent = True
        except Exception as exc:
            self.get_logger().error(f'MIT 阻尼急停发送失败：{exc}')
        self.get_logger().error(f'MIT 故障锁定：{reason}')
        self.fault_pub.publish(String(data=str(reason)))

    def check_velocity_health(self, source, *, stamp_age=None):
        now = time.time()
        accepted_age = None if self.velocity_seen is None else time.monotonic() - self.velocity_seen
        deadline = self.motors_ready_until
        permitted = self._check_can_control()
        if not permitted and self.velocity_seen is None:
            # Ignore unsolicited commands while inactive.
            return False
        causes = []
        if source == 'watchdog' and accepted_age >= self.timeout:
            causes.append('速度命令超时')
        if stamp_age is not None and not 0 <= stamp_age < self.timeout:
            causes.append('速度命令时间戳异常' if stamp_age < 0 else '速度命令超时')
        if now >= deadline:
            causes.append('电机就绪状态过期' if deadline else '电机就绪状态无效')
        if not permitted:
            causes.append('控制许可失效')
        if not causes:
            return True
        details = [f'来源={source}', f'命令时限={self.timeout*1000:.0f}ms',
                   f'control_ready={self.control_ready}', f'enable_flag={self.enable_flag}',
                   f'control_enabled={self.control_enabled}']
        if accepted_age is not None:
            details.append(f'距上次接受速度命令={accepted_age*1000:.1f}ms')
            if getattr(self, 'velocity_wall', None) is not None:
                shift = (now-self.velocity_wall)-accepted_age
                details.append(f'系统与单调时钟增量差={shift*1000:+.1f}ms')
        if stamp_age is not None:
            details.append(f'当前命令年龄={stamp_age*1000:.1f}ms')
        if deadline:
            details.append(f'就绪剩余={(deadline-now)*1000:.1f}ms')
        evidence = getattr(self, 'last_motor_diagnostics', None)
        if evidence is None:
            details.append('逐轴诊断尚无快照')
        else:
            connected, motors = evidence
            details.append(f'上次诊断连接状态={connected}')
            for joint, timestamp, enabled, raw, status in motors:
                age = f'{(now-timestamp)*1000:.1f}ms' if timestamp else 'unknown'
                details.append(f'{joint}[反馈年龄={age},enabled={enabled},raw={raw},{status}]')
        self.velocity_fault('、'.join(causes) + ' | ' + ' '.join(details))
        for cause in causes:
            self.get_logger().error(f'MIT 触发项 [{source}] {cause}')
        return False

    @_serialized
    def velocity_watchdog(self):
        if self.velocity_seen is not None:
            self.check_velocity_health('watchdog')
        if self.brake is not None:
            # Avoid sending two identical CAN batches as a delayed timer resumes.
            if (getattr(self, '_hold_thread', None) is not None and not self.control_enabled
                    and self.last_brake_tick >= self.brake.duration and self.last_brake_tick > 0.
                    and time.monotonic()-self.brake_start-self.last_brake_tick < .005):
                return
            self._brake_tick()

    def _brake_tick(self):
        if self.brake is not None:
            try:
                if not self.enable_flag or time.time() >= self.motors_ready_until:
                    raise ValueError('MIT 制动或保持期间驱动未就绪')
                started = time.monotonic()
                elapsed = started-self.brake_start
                gap = elapsed-self.last_brake_tick
                phase = '保持' if self.last_brake_tick >= self.brake.duration else '制动'
                if gap >= self.timeout:
                    raise ValueError(f'MIT {phase}指令周期超时，间隔={gap*1000:.1f}ms，'
                                     f'上次写入={self.last_write_duration*1000:.1f}ms，'
                                     f'距开始={elapsed:.3f}s')
                self.last_brake_tick = elapsed
                self.reference = self.brake.sample(elapsed)
                self.write_reference(*self.reference)
                self.last_write_duration = time.monotonic()-started
                if self.last_write_duration >= self.timeout:
                    raise ValueError(f'MIT {phase}写入超时，耗时={self.last_write_duration*1000:.1f}ms')
            except Exception as exc:
                self.velocity_fault(str(exc))

    @_serialized
    def velocity_callback(self, msg):
        if not self.control_enabled or getattr(self, 'mit_fault_reason', ''):
            return
        stamp = msg.header.stamp.sec+1e-9*msg.header.stamp.nanosec
        if stamp <= self.permit_stamp or stamp <= self.last_stamp:
            if self.velocity_seen is not None:
                self.check_velocity_health('callback')
            return
        try:
            age = self.get_clock().now().nanoseconds*1e-9-stamp
            if not self.check_velocity_health('callback', stamp_age=age):
                return
            velocity = vector(msg.velocity, 6)
            if list(msg.name) != JOINTS or msg.effort or np.any(abs(velocity) > HARDWARE_JOINT_SPEED_LIMITS):
                raise ValueError('关节顺序、字段或速度越限')
            if self.count_publishers('control/mit_reference') != 1:
                raise ValueError('速度控制来源冲突')
            self.last_stamp, self.velocity_seen = stamp, time.monotonic()
            self.velocity_wall = time.time()
            position = vector(msg.position, 6)
            if self.reference is None or self.brake is not None:
                measured = self.measured_position()
                delta = abs(position-measured)
                if getattr(self, 'visual_zero_start', False) and self.reference is None:
                    # Guard seeds exactly at the legal face for an out-of-bounds
                    # measurement. Keep the ordinary alignment check on all other axes.
                    if -MIT_ZERO_START_TOLERANCE <= measured[1] < 0. and position[1] == self.lower[1] == 0.:
                        delta[1] = 0.
                    if 0. < measured[2] <= MIT_ZERO_START_TOLERANCE and position[2] == self.upper[2] == 0.:
                        delta[2] = 0.
                if getattr(self, 'mit_only', False) and self.brake is not None:
                    # The held PD error provides static load torque. Re-seeding
                    # from the sagged measurement would remove it at every resume.
                    if (np.any(self.reference[1]) or not np.array_equal(position, self.reference[0])
                            or np.max(abs(measured-self.resume_measurement)) > .01):
                        raise ValueError('MIT 恢复首帧与锁存参考不一致或实测位置已变化')
                    delta = abs(measured-self.resume_measurement)
                if np.any(velocity) or np.max(delta) > .01:
                    raise ValueError('MIT 首帧需要从静止反馈位置开始')
            self.write_reference(position, velocity)
            self.brake = None
            self.reference = (position, velocity)
            self.is_mit_mode = True
        except Exception as exc:
            self.velocity_fault(str(exc))

    @_serialized
    def _joint_states_callback(self, msg):
        if getattr(self, 'mit_only', False):
            return
        if not self.control_enabled or getattr(self, 'mit_fault_reason', ''):
            return
        stamp = msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec
        if stamp <= self.permit_stamp:
            return
        if self.brake is not None:
            try:
                if list(msg.name) != JOINTS or np.max(abs(vector(msg.position, 6)-self.measured_position())) > .01:
                    raise ValueError('MIT 保持切换到位置计划时首帧偏离实测位置')
                if not self._check_can_control():
                    raise ValueError('MIT 保持切换到位置计划时控制许可失效')
                super()._joint_states_callback(msg)
                self.brake = self.reference = None
            except Exception as exc:
                self.velocity_fault(str(exc))
            return
        if self.reference is not None:
            self.velocity_fault('位置与速度命令同时到达')
            return
        super()._joint_states_callback(msg)

    @_serialized
    def _control_gate_callback(self, request, response):
        if request.data and getattr(self, 'mit_fault_reason', ''):
            response.success, response.message = False, self.mit_fault_reason
            return response
        if request.data and getattr(self, 'mit_only', False):
            if self.control_enabled:
                response.success, response.message = False, 'MIT 控制门已开启，拒绝重复接管'
                return response
            try:
                self.require_mit()
                self.resume_measurement = self.measured_position()
                if self.brake is not None and (self.last_brake_tick <= 0. or
                        self.last_brake_tick < self.brake.duration or np.any(self.reference[1])):
                    raise ValueError('等待 MIT 制动末帧写入')
            except Exception as exc:
                response.success, response.message = False, str(exc)
                return response
        if not request.data:
            self.begin_brake()
        elif self.brake is not None:
            try:
                goal, _ = self.brake.sample(self.brake.duration)
                if (time.monotonic()-self.brake_start < self.brake.duration or
                        np.max(abs(self.measured_position()-goal)) > self.following_error):
                    raise ValueError('等待 MIT 停稳')
            except ValueError as exc:
                response.success, response.message = False, str(exc)
                return response
        response = super()._control_gate_callback(request, response)
        if request.data and response.success:
            self.permit_stamp = self.get_clock().now().nanoseconds*1e-9
            if getattr(self, 'mit_only', False):
                held = None if self.brake is None else self.reference[0].tolist()
                response.message = json.dumps({'mit_hold_rad': held}, allow_nan=False)
                self.get_logger().info(f'MIT 已确认，开门实测={self.resume_measurement.tolist()}，锁存={held}')
        return response

    @_serialized
    def _hold_position_callback(self, request, response, *, close_gate=True):
        if close_gate:
            self.control_enabled = False
        self.begin_brake()
        if getattr(self, 'mit_fault_reason', ''):
            self.control_enabled = False
            response.success = False
            response.message = 'MIT 故障后位置保持未确认：' + self.mit_fault_reason
            return response
        if self.brake is not None:
            response.success, response.message = True, 'MIT 制动已受理，停稳状态由反馈确认'
            return response
        if getattr(self, 'mit_only', False):
            # A stop can arrive before the first accepted reference. Do not
            # seize control from an unknown owner or invoke the position API.
            response.success = False
            response.message = '尚无已接管的 MIT 参考，未下发位置命令，无法确认保持'
            return response
        result = super()._hold_position_callback(request, response, close_gate=close_gate)
        if not result.success:
            self.mit_fault_reason = result.message
        return result
