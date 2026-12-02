"""Joint feedback and requests to the existing guarded gamepad session."""
from collections import deque
from dataclasses import dataclass
import json
import math
from threading import Lock, Thread
import time
from uuid import uuid4

import numpy as np

from scripts.task.common.schema import JOINTS
from .session import BASE, FLANGE, date_now


JOINT_TOPICS = ('/piper_servo/feedback/joint_states', '/feedback/joint_states')
STILL_S = 0.50
MAX_AGE_S = 0.50
MAX_GAP_S = 0.12
MAX_JOINT_SPAN_DEG = 0.10


@dataclass(frozen=True)
class JointReading:
    stamp_ns: int
    arrived_at: float
    positions: tuple


class StillWindow:
    def __init__(self):
        self.readings = deque(maxlen=512)

    def clear(self):
        self.readings.clear()

    def push(self, reading):
        if self.readings:
            last = self.readings[-1]
            if reading.stamp_ns < last.stamp_ns:
                return
            if reading.stamp_ns == last.stamp_ns and reading.positions == last.positions:
                return
            if (reading.stamp_ns == last.stamp_ns
                    or reading.stamp_ns - last.stamp_ns > MAX_GAP_S * 1e9
                    or reading.arrived_at - last.arrived_at > MAX_GAP_S):
                self.clear()
        self.readings.append(reading)
        cutoff = reading.stamp_ns - int(STILL_S * 1e9)
        while len(self.readings) > 1 and self.readings[1].stamp_ns <= cutoff:
            self.readings.popleft()

    def stationary(self, now_ns, monotonic_now):
        if not self.readings:
            raise ValueError('等待六轴实测反馈')
        first, last = self.readings[0], self.readings[-1]
        age = (now_ns - last.stamp_ns) * 1e-9
        if not -0.05 <= age <= MAX_AGE_S or monotonic_now - last.arrived_at > MAX_AGE_S:
            raise ValueError('关节反馈已过期或源时钟不一致')
        span_s = (last.stamp_ns - first.stamp_ns) * 1e-9
        if span_s < STILL_S:
            raise ValueError('等待完整的停稳窗口')
        degrees = np.degrees(np.ptp(np.asarray([item.positions for item in self.readings]), axis=0))
        if degrees.max() > MAX_JOINT_SPAN_DEG:
            raise ValueError('机械臂尚未停稳，请松开手柄后等待')
        return last, span_s, float(degrees.max())


def ordered_positions(names, positions):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('关节反馈字段不完整或有关节重名')
    by_name = dict(zip(names, positions))
    try:
        arm = tuple(float(by_name[name]) for name in JOINTS)
    except KeyError as exc:
        raise ValueError(f'缺少 {exc.args[0]} 实测反馈') from exc
    if not all(map(math.isfinite, arm)):
        raise ValueError('实测关节位置无效')
    return arm


class RosFeedback:
    """Observe the flange and request return through the gamepad backend."""

    def __init__(self, topic=None):
        from pathlib import Path
        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String, UInt64
        from piper_servo_tracking.srv import GamepadCalibrationReturn

        from scripts.task.servo_tracking.core import RobotModel

        urdf = (Path(get_package_share_directory('agx_arm_description')) /
                'agx_arm_urdf/piper_l/urdf/piper_l_description.urdf')
        self.model = RobotModel(urdf.read_text(encoding='utf-8'), base=BASE, tip=FLANGE)
        self.kinematics_sha256 = self.model.kinematics_sha256()
        self.topics = (topic,) if topic else JOINT_TOPICS
        self.window = StillWindow()
        self.lock = Lock()
        self.endpoint = None
        self.message = '正在发现实机反馈'
        self.invalid_feedback = None
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = None
        self.executor = None
        self.thread = None
        try:
            self.node = rclpy.create_node(
                f'piper_tcp_calibration_{uuid4().hex[:8]}', context=self.context,
                enable_rosout=False, start_parameter_services=False,
            )
            qos = QoSProfile(depth=12, reliability=ReliabilityPolicy.BEST_EFFORT)
            for subscribed_topic in self.topics:
                self.node.create_subscription(JointState, subscribed_topic,
                                              self._callback(subscribed_topic), qos)
            self.gamepad = {}, 0.
            self.return_message, self.heartbeat_message = GamepadCalibrationReturn, UInt64
            self.return_client = self.node.create_client(GamepadCalibrationReturn,
                                                         '/piper_servo/gamepad/calibration_return')
            self.return_heartbeat = self.node.create_publisher(UInt64,
                '/piper_servo/gamepad/calibration_return_heartbeat', 1)
            self.node.create_subscription(String, '/piper_servo/gamepad/backend_status', self._on_gamepad, 1)
            self.node.create_timer(0.12, self._discover)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.thread = Thread(target=self.executor.spin, daemon=True, name='tcp-calibration-feedback')
            self.thread.start()
        except Exception:
            self.close()
            raise

    def _callback(self, topic):
        def receive(message):
            self._receive(message, topic)
        return receive

    def _discover(self):
        with self.lock:
            self._refresh_source()

    def _refresh_source(self):
        present = [(topic, entry) for topic in self.topics
                   for entry in self.node.get_publishers_info_by_topic(topic)]
        endpoint = None
        if not present:
            message = '等待实机关节反馈发布者'
        elif len(present) != 1:
            if len({topic for topic, _ in present}) == 1:
                message = '同一话题有多个发布者，请检查正在运行的驱动'
            else:
                message = '检测到多个实机反馈源，请用 --topic 选择一个话题'
        else:
            topic, publisher = present[0]
            if publisher.topic_type != 'sensor_msgs/msg/JointState':
                message = '选择的反馈话题类型不是 JointState'
            else:
                name = f"{publisher.node_namespace.rstrip('/')}/{publisher.node_name}"
                endpoint = (topic, name, bytes(publisher.endpoint_gid))
                message = f'{topic}  ·  {name}'
        if endpoint != self.endpoint:
            self.window.clear()
            self.invalid_feedback = None
        self.endpoint, self.message = endpoint, message

    def _receive(self, message, topic):
        with self.lock:
            if self.endpoint is None or topic != self.endpoint[0]:
                return
            try:
                positions = ordered_positions(message.name, message.position)
                stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
                age = (self.node.get_clock().now().nanoseconds - stamp) * 1e-9
                if stamp <= 0 or not -0.05 <= age <= MAX_AGE_S:
                    raise ValueError('关节反馈已过期或源时钟不一致')
            except ValueError as exc:
                self.window.clear()
                self.invalid_feedback = str(exc)
                return
            self.invalid_feedback = None
            self.window.push(JointReading(stamp, time.monotonic(), positions))

    def _stationary(self):
        if self.invalid_feedback is not None:
            raise ValueError(self.invalid_feedback)
        return self.window.stationary(self.node.get_clock().now().nanoseconds, time.monotonic())

    def status(self):
        with self.lock:
            if self.endpoint is None:
                return self.message, False
            topic = self.endpoint[0]
            try:
                self._stationary()
            except ValueError as exc:
                return f'{topic}  ·  {exc}', False
            return f'{topic}  ·  实测已停稳', True

    def capture(self):
        with self.lock:
            self._refresh_source()
            if self.endpoint is None:
                raise ValueError(self.message)
            sample, duration, joint_span = self._stationary()
            topic, publisher, gid = self.endpoint
        pose = self.model.pose(sample.positions)
        measurement = {
            'stamp_ns': sample.stamp_ns, 'captured_at': date_now().isoformat(),
            'joints_rad': list(sample.positions), 'position_m': pose[:3].tolist(),
            'orientation_xyzw': pose[3:].tolist(), 'publisher_gid': gid.hex(),
            'stationary_s': duration, 'joint_span_deg': joint_span,
        }
        source = {'topic': topic, 'publisher': publisher,
                  'ros_domain_id': self.context.get_domain_id(), 'kinematics_sha256': self.kinematics_sha256}
        return measurement, source

    def _on_gamepad(self, message):
        try:
            data = json.loads(message.data)
        except ValueError:
            return
        if isinstance(data, dict):
            with self.lock:
                self.gamepad = data, time.monotonic()

    def gamepad_status(self):
        with self.lock:
            data, received = self.gamepad
            return data if time.monotonic() - received <= .5 else {}

    def return_unavailable_reason(self):
        if not self.return_client.service_is_ready():
            return '回位需要启动同一 ROS Domain 的实机手柄控制'
        status = self.gamepad_status()
        if status.get('mode') != 'real':
            return '等待同一 ROS Domain 的实机手柄状态'
        if status.get('state') in ('LOCKED', 'STOP_UNKNOWN'):
            return '手柄会话已锁定，请在手柄界面检查并恢复'
        if not status.get('servo_switched'):
            return '等待实机手柄后台就绪'
        with self.lock:
            if self.endpoint is None:
                return self.message
            if self.endpoint[0] != JOINT_TOPICS[0]:
                return f'回位需用 --topic {JOINT_TOPICS[0]} 打开标定工具'
        if status.get('state') not in ('WAITING', 'ARMED') or not status.get('selection_ready'):
            return '松开 LB/B/Y 并让摇杆回中，等机械臂停稳后再回位'
        return ''

    def request_return(self, request_id, joints):
        reason = self.return_unavailable_reason()
        if reason:
            raise ValueError(reason)
        return self.return_client.call_async(self.return_message.Request(request_id=request_id, joints=joints))

    def keep_return_alive(self, request_id):
        self.return_heartbeat.publish(self.heartbeat_message(data=request_id))

    def cancel_return(self, request_id):
        if self.return_client.service_is_ready():
            self.return_client.call_async(self.return_message.Request(request_id=request_id, cancel=True))

    def close(self):
        if self.executor is not None:
            self.executor.shutdown(timeout_sec=2)
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=2)
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()
