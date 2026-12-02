"""D405/virtual colour-frame source for ArUco preview and visual Servo."""
import json

import cv2
from builtin_interfaces.msg import Time
from cv_bridge import CvBridge, CvBridgeError
from message_filters import SimpleFilter, Subscriber, TimeSynchronizer
from piper_servo_tracking.msg import ArucoFrame, ArucoMarker
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String

from scripts.task.common.aruco import Camera
from scripts.tools.handeye_calibration.chessboard import CaptureClock, PROJECTION_QOS, camera_intrinsics
from .aruco import FRAME_TOPIC, SquareDetector, aruco_settings
from .geometry import SIM_FRAME, settings


def marker_message(board, area, center_distance):
    return ArucoMarker(id=board.id, center=board.center.tolist(), normal=board.normal.tolist(),
                       corners=board.corners.ravel().tolist(), reprojection_px=board.reprojection_px,
                       area_px=float(area), center_distance_px=float(center_distance))


class ArucoSource(Node):
    def __init__(self, config=None, observe=False):
        super().__init__('visual_aruco')
        cfg = config if config is not None else settings(self.declare_parameter('visual_config', '').value)
        sim = self.declare_parameter('simulated_camera', False).value
        options = aruco_settings(cfg, sim=sim)
        self.dictionary = options[0]
        if not self.dictionary:
            raise ValueError('请在视觉任务配置中填写 aruco.dictionary')
        self.detector = SquareDetector(options)
        self.frame = SIM_FRAME if sim else cfg['frame']
        color = '/piper_servo/sim/camera/color' if sim else cfg['color_topic']
        self.max_age_ns = int(cfg['max_age_s']*1e9)
        self.bridge = CvBridge()
        self.capture_clock = None if sim else CaptureClock()
        self.enabled, self.observe, self.locked = observe, observe, None
        self.pair, self.last_stamp, self.projection_key = None, 0, None
        self.raw_topic = color+'/image_raw'
        self.image, self.reader, self.reliability = SimpleFilter(), None, None
        self.refresh_image_subscription()
        self.create_timer(.25, self.refresh_image_subscription)
        sources = [self.image, Subscriber(self, CameraInfo, color+'/camera_info',
                                          qos_profile=qos_profile_sensor_data)]
        if not sim:
            from realsense2_camera_msgs.msg import Metadata
            sources.append(Subscriber(self, Metadata, color+'/metadata', qos_profile=qos_profile_sensor_data))
        self.sync = TimeSynchronizer(sources, 5)
        self.sync.registerCallback(self.queue)
        topic = '/piper_servo/vision/aruco_observe' if observe else FRAME_TOPIC
        self.results = self.create_publisher(ArucoFrame, topic, 1)
        self.projection = self.create_publisher(CameraInfo, topic+'/camera_info', PROJECTION_QOS)
        self.preview = self.create_publisher(Image, topic+'/preview', qos_profile_sensor_data)
        if not observe:
            self.create_subscription(String, '/piper_servo/status', self.status, 1)
        self.create_timer(.01, self.process)

    def refresh_image_subscription(self):
        reliable = ReliabilityPolicy.RELIABLE
        sources = self.get_publishers_info_by_topic(self.raw_topic)
        policy = (reliable if sources and all(s.qos_profile.reliability == reliable for s in sources)
                  else ReliabilityPolicy.BEST_EFFORT)
        if policy != self.reliability:
            if self.reader is not None:
                self.destroy_subscription(self.reader)
            self.reader = self.create_subscription(Image, self.raw_topic, self.image.signalMessage,
                                                   QoSProfile(depth=2, reliability=policy))
            self.reliability = policy

    def status(self, msg):
        status = json.loads(msg.data)
        enabled = status.get('visual_target_type') == 'aruco'
        if enabled != self.enabled:
            self.pair = None
            self.detector.previous.clear()
        self.enabled, self.locked = enabled, status.get('visual_locked_id')

    def queue(self, image, info, metadata=None):
        if image.header.frame_id != self.frame or info.header.frame_id != self.frame:
            return
        stamp = image.header.stamp.sec*10**9 + image.header.stamp.nanosec
        if metadata is not None:
            if metadata.header.frame_id != self.frame:
                return
            try:
                stamp = self.capture_clock.stamp(json.loads(metadata.json_data), self.get_clock().now().nanoseconds)
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                if self.enabled:
                    self.get_logger().warning(f'ArUco 曝光时间不可用：{exc}', throttle_duration_sec=2.)
                return
        if self.enabled and stamp > self.last_stamp and (self.pair is None or stamp > self.pair[0]):
            self.pair = stamp, image, info

    def process(self):
        if self.pair is None:
            return
        stamp, image, info = self.pair
        self.pair = None
        self.last_stamp = stamp
        if not 0 <= self.get_clock().now().nanoseconds-stamp <= self.max_age_ns:
            return
        try:
            if (info.width, info.height) != (image.width, image.height):
                raise ValueError('彩色图和内参尺寸不匹配')
            k, d = camera_intrinsics(info)
            camera = Camera(info.width, info.height, k, d)
            gray = self.bridge.imgmsg_to_cv2(image, 'mono8')
            quads, valid = self.detector.detect(gray, camera, stamp*1e-9)
        except (CvBridgeError, ValueError, cv2.error) as exc:
            self.get_logger().warning(f'ArUco 图像无效：{exc}', throttle_duration_sec=2.)
            return
        if self.get_clock().now().nanoseconds-stamp > self.max_age_ns:
            return
        key = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
        if key != self.projection_key:
            self.projection.publish(info)
            self.projection_key = key
        sec, nanosec = divmod(stamp, 10**9)
        header = Header(frame_id=self.frame, stamp=Time(sec=sec, nanosec=nanosec))
        ids = [marker_id for marker_id, _ in quads]
        self.results.publish(ArucoFrame(header=header, dictionary=self.dictionary, detected_ids=ids,
                                       markers=[marker_message(*value) for value in valid.values()]))
        if self.observe:
            self.get_logger().info(
                f'{self.dictionary} · 识别 {ids} · 有效深度(m) '
                f'{ {i: round(value[0].center[2], 3) for i, value in valid.items()} }',
                throttle_duration_sec=0.35)
        if self.preview.get_subscription_count():
            self.draw_preview(gray, header, quads, valid)

    def draw_preview(self, gray, header, quads, valid):
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for marker_id, pixels in quads:
            points = pixels.round().astype('int32')
            color = (70, 230, 70) if marker_id == self.locked and marker_id in valid else (0, 190, 255)
            cv2.polylines(image, [points], True, color, 2)
            label = str(marker_id)
            if marker_id in valid:
                board = valid[marker_id][0]
                label += f'  {board.center[2]:.3f} m'
            cv2.putText(image, label, tuple(points[0]), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
        if not quads:
            cv2.putText(image, 'ArUco: waiting', (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 190, 255), 2)
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        msg.header = header
        self.preview.publish(msg)


def run(cfg=None, observe=False):
    rclpy.init(args=[] if observe else None)
    cv2.setNumThreads(2)
    node = ArucoSource(cfg, observe)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    run()
