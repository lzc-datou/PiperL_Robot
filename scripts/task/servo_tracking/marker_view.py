"""RViz input and display only. The simulation thread owns IK and plant state."""
import threading
import time

from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from rclpy.qos import QoSProfile
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback

from scripts.task.common.servo_rviz import LiveView
from scripts.task.common.servo_messages import pose_message, pose_values
from .node import make_marker
from .marker_target import manual_pose


class MarkerView(LiveView):
    def configure(self):
        self.info = 'MoveJ · 200 Hz · 五维'
        self.detail = '滑块调整仿真时钟倍率'
        self.lock = threading.Lock()
        self.pending_input = self.client = None
        self.realign = False
        self.pose = self.latest[2].copy()
        self.server = InteractiveMarkerServer(self.node, 'target', feedback_sub_qos=QoSProfile(depth=8))
        marker = make_marker(self.pose, {'simulation_joint_coordinates': 'driver'}, True)
        self.server.insert(marker, feedback_callback=self.feedback)
        self.server.applyChanges()

    def align(self):
        self.server.setPose('tcp_target', pose_message(self.pose))
        self.server.applyChanges()

    def feedback(self, msg):
        if msg.marker_name != 'tcp_target' or msg.header.frame_id != 'base_link':
            return
        with self.lock:
            if self.paused:
                self.align()
                return
            if msg.event_type == Feedback.MOUSE_DOWN:
                if self.client is None:
                    self.client, self.name = msg.client_id, msg.control_name
                    self.seen = time.monotonic()
                return
            if self.client is None or self.client != msg.client_id:
                return
            self.seen = time.monotonic()
            if msg.event_type not in (Feedback.POSE_UPDATE, Feedback.MOUSE_UP):
                return
            stamp = msg.header.stamp
            age = (self.node.get_clock().now().nanoseconds-stamp.sec*10**9-stamp.nanosec)*1e-9
            dragging = msg.event_type == Feedback.POSE_UPDATE
            try:
                if (stamp.sec or stamp.nanosec) and not -.01 <= age <= .20:
                    raise ValueError('拖动样本过期')
                self.pose = manual_pose(self.pose, pose_values(msg.pose), self.name)
                self.pending_input = self.pose, self.name, dragging
                self.detail = '拖动中' if dragging else '已松手，保持目标'
            except ValueError as exc:
                self.pause(str(exc))
            if not dragging:
                self.client = None
                self.align()

    def pause(self, reason):
        self.paused = self.realign = True
        self.detail = reason
        self.client = self.pending_input = None

    def reject(self, reason):
        with self.lock:
            self.pause(reason)
        print('理想仿真暂停，重新开启后对齐反馈', reason, flush=True)

    def consume(self):
        with self.lock:
            if self.client is not None and time.monotonic()-self.seen > .5:
                self.client = None
                self.pending_input = self.pose, self.name, False
                self.detail = '拖动已超时，撤销速度前馈'
            result = self.pending_input, self.realign
            self.pending_input = None
            self.realign = False
            return result

    def control(self, action):
        def callback(request, response):
            with self.lock:
                if action == 'start':
                    self.paused = False
                    self.detail = '滑块调整仿真时钟倍率'
                else:
                    self.pause('已暂停，开启后从当前反馈继续')
                if self.realign:
                    self.pose = self.fk(self.latest[1])
                    self.align()
                    self.update((*self.latest[:2], self.pose))
            response.success = True
            return response
        return callback
