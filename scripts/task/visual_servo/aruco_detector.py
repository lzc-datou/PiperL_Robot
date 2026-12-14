"""Exposure-matched native RGB-D source for board preview and visual Servo."""
import json
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped

import cv2
from builtin_interfaces.msg import Time
from cv_bridge import CvBridge, CvBridgeError
from message_filters import SimpleFilter, Subscriber, TimeSynchronizer, ApproximateTimeSynchronizer
from piper_servo_tracking.msg import ArucoFrame, ArucoMarker
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String

from scripts.task.common.aruco import Board, Camera
from scripts.task.common.board_depth import fit_native
from scripts.tools.handeye_calibration.quality import checked_transform
from scripts.tools.handeye_calibration.chessboard import BoardSearch, CaptureClock, PROJECTION_QOS, camera_intrinsics, ordered_corners
from .aruco import FRAME_TOPIC, PREVIEW_TOPIC, SquareDetector, aruco_settings
from .geometry import POSE_TOPIC, SIM_FRAME, SIM_TOPIC, settings, uses_joint_qp


def marker_message(board, area, center_distance, *, corner_rays=None):
    full = isinstance(board, Board)
    # Centre-only depth still gives the observed image footprint. Approximate
    # corner ranges with centre depth for short-horizon visibility prediction.
    corners = board.corners if full else (corner_rays*board.center[2] if corner_rays is not None else np.zeros((4, 3)))
    return ArucoMarker(id=board.id, center=board.center.tolist(),
                       normal=board.normal.tolist() if full else [0.]*3,
                       corners=corners.ravel().tolist(),
                       area_px=float(area), center_distance_px=float(center_distance))


def chessboard_depth(gray, pattern, stamp, camera, depth, dc, extrinsic, search=None, *, allow_center=False):
    corners = None
    if (search is not None and search.previous_corners is not None
            and 0 < stamp-search.previous_stamp <= .22 and gray.shape == search.previous_gray.shape):
        corners = search.track(gray, pattern)
    if corners is None:
        corners = ordered_corners(gray, pattern, fast=True)
    if corners is None:
        padded = cv2.copyMakeBorder(gray, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
        corners = ordered_corners(padded, pattern)
        if corners is not None:
            corners -= 12
            if np.any(corners < 0) or np.any(corners >= gray.shape[::-1]):
                corners = None
    if corners is None:
        return [], {}
    if search is not None:
        search.seed(gray, corners, stamp)
    nx = pattern[0]
    uv = corners.reshape(-1, 2)[[0, nx-1, -1, -nx]]
    quads = [(0, uv)]
    try:
        board = fit_native(0, stamp, uv, camera, depth, dc, extrinsic)
    except ValueError:
        return quads, {}
    return quads, {0: (board, 0., 0.)} if allow_center or isinstance(board, Board) else {}


def chessboard_frame(board, pattern, square):
    x = board.corners[1]-board.corners[0]
    x /= np.linalg.norm(x)
    z = np.cross(x, board.corners[3]-board.corners[0])
    z /= np.linalg.norm(z)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    frame[:3, 3] = board.center-frame[:3, :3] @ (np.r_[np.array(pattern)-1, 0.]*square/2)
    return frame


class RGBDProcessor:
    """Shared pixel/depth measurement and publication. No scene poses or joint state."""

    def __init__(self, node, cfg, *, chess, sim, observe=False, display=None):
        self.node, self.chess, self.observe = node, chess, observe
        self.display = display
        self.bridge = CvBridge()
        self.search = BoardSearch(tracking=True) if chess else None
        self.projection_key = None
        self.max_age_ns = int(cfg['max_age_s']*1e9)
        self.pattern, self.square = cfg['pattern'], cfg['size']
        options = aruco_settings(cfg, sim=sim)
        self.dictionary = options[0]
        if not chess and not self.dictionary:
            raise ValueError('请在视觉任务配置中填写 aruco.dictionary')
        self.detector = None if chess else SquareDetector(
            options, refine_normal=cfg.get('aruco_refine_normal', False), fit_edges=uses_joint_qp(cfg))
        self.frame = SIM_FRAME if sim else cfg['frame']
        topic = (SIM_TOPIC if sim else POSE_TOPIC) if chess else ('/piper_servo/vision/aruco_observe' if observe else FRAME_TOPIC)
        self.results = node.create_publisher(PoseStamped if chess else ArucoFrame, topic, 1)
        self.center_frames = node.create_publisher(ArucoFrame, topic+'/centers', 1) if chess else None
        if chess:
            self.misses = node.create_publisher(Header, topic+'/not_visible', 1)
        self.projection = node.create_publisher(CameraInfo, topic+'/camera_info', PROJECTION_QOS)
        preview = ('/piper_servo/sim/result' if sim else '/handeye/chessboard/result') if chess else topic+'/preview'
        self.preview = node.create_publisher(Image, preview, qos_profile_sensor_data)

    def detect(self, stamp, info, gray, camera, metres, dc, extrinsic, locked):
        if not 0 <= self.node.get_clock().now().nanoseconds-stamp <= self.max_age_ns:
            return
        if (gray.shape != (camera.height, camera.width) or metres.shape != (dc.height, dc.width)
                or info.header.frame_id != self.frame):
            raise ValueError('RGB-D 尺寸或坐标系不匹配')
        if self.chess:
            quads, valid = chessboard_depth(gray, self.pattern, stamp*1e-9, camera, metres, dc, extrinsic, self.search, allow_center=True)
        else:
            quads, valid = self.detector.detect(gray, camera, stamp*1e-9, metres, dc, extrinsic)
        if not 0 <= self.node.get_clock().now().nanoseconds-stamp <= self.max_age_ns:
            return
        key = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
        if key != self.projection_key:
            self.projection.publish(info)
            self.projection_key = key
        sec, nanosec = divmod(stamp, 10**9)
        header = Header(frame_id=self.frame, stamp=Time(sec=sec, nanosec=nanosec))
        ids = [marker_id for marker_id, _ in quads]
        pixels = dict(quads)
        markers = [marker_message(*value, corner_rays=camera.rays(pixels[i]) if not isinstance(value[0], Board)
                                  else None) for i, value in valid.items()]
        if self.chess:
            self.center_frames.publish(ArucoFrame(header=header, detected_ids=ids, markers=markers))
            if valid and isinstance(valid[0][0], Board):
                from geometry_msgs.msg import Point, Quaternion
                frame = chessboard_frame(valid[0][0], self.pattern, self.square)
                pose = PoseStamped(header=header)
                pose.pose.position = Point(**dict(zip('xyz', frame[:3, 3])))
                quaternion = Rotation.from_matrix(frame[:3, :3]).as_quat()
                pose.pose.orientation = Quaternion(**dict(zip('xyzw', quaternion)))
                self.results.publish(pose)
            else:
                self.misses.publish(header)
        else:
            self.results.publish(ArucoFrame(header=header, dictionary=self.dictionary, detected_ids=ids,
                                           markers=markers))
        if self.observe:
            self.node.get_logger().info(
                f'{self.dictionary} · 识别 {ids} · 有效深度(m) '
                f'{ {i: round(value[0].center[2], 3) for i, value in valid.items()} }',
                throttle_duration_sec=0.35)
        outputs = [pub for pub in (self.preview, self.display) if pub is not None and pub.get_subscription_count()]
        if outputs:
            msg = self.draw_preview(gray, header, quads, valid, locked)
            for pub in outputs:
                pub.publish(msg)

    def draw_preview(self, gray, header, quads, valid, locked):
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for marker_id, pixels in quads:
            points = pixels.round().astype('int32')
            color = (70, 230, 70) if marker_id == locked and marker_id in valid else (0, 190, 255)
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
        return msg


class ArucoSource(Node):
    def __init__(self, config=None, observe=False, chess=False, simulated=None):
        super().__init__('depth_chessboard' if chess else 'visual_aruco')
        self.chess = chess
        cfg = config if config is not None else settings(self.declare_parameter('visual_config', '').value)
        sim = self.declare_parameter('simulated_camera', False).value if simulated is None else simulated
        self.sim = sim
        self.process_on_arrival = uses_joint_qp(cfg)
        if self.process_on_arrival:
            cv2.setNumThreads(1)
        direct = not (observe or chess) and cfg.get('joint_solver') == 'unified'
        display = self.create_publisher(Image, PREVIEW_TOPIC, qos_profile_sensor_data) if direct else None
        self.processor = RGBDProcessor(self, cfg, chess=chess, sim=sim, observe=observe, display=display)
        self.frame = self.processor.frame
        color = '/piper_servo/sim/camera/color' if sim else cfg['color_topic']
        self.max_age_ns = int(cfg['max_age_s']*1e9)
        self.bridge = CvBridge()
        self.capture_clock = None if sim else CaptureClock()
        self.enabled, self.locked = observe, None
        self.pair, self.last_stamp = None, 0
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
        # Keep metadata and intrinsics exact; only colour versus native depth may skew.
        base = color.rsplit('/', 1)[0]
        self.depth_info = None
        self.extrinsic = np.eye(4) if sim else None
        if not sim:
            from realsense2_camera_msgs.msg import Extrinsics
            self.create_subscription(Extrinsics, base+'/extrinsics/depth_to_color', self.on_extrinsic,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(CameraInfo, base+'/depth/camera_info', self.on_depth_info, qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, base+'/depth/image_rect_raw', qos_profile=qos_profile_sensor_data)
        self.metadata_packets = {}
        self.colour_keys = SimpleFilter()
        self.sync.registerCallback(self.colour_packet)
        self.rgbd = ApproximateTimeSynchronizer([self.colour_keys, self.depth_sub], 6, .012)
        self.rgbd.registerCallback(self.rgbd_packet)
        if not observe and not chess:
            self.create_subscription(String, '/piper_servo/status', self.status, 1)
        self.enabled = self.enabled or chess
        if not self.process_on_arrival:
            self.create_timer(.01, self.process)

    @staticmethod
    def key(image):
        return image.header.stamp.sec*10**9+image.header.stamp.nanosec

    def colour_packet(self, image, info, metadata=None):
        self.metadata_packets[self.key(image)] = info, metadata
        while len(self.metadata_packets) > 8:
            self.metadata_packets.pop(next(iter(self.metadata_packets)))
        self.colour_keys.signalMessage(image)

    def rgbd_packet(self, image, depth):
        packet = self.metadata_packets.pop(self.key(image), None)
        info = packet[0] if packet and self.sim else self.depth_info
        if (packet and info is not None and self.extrinsic is not None
                and info.header.frame_id == depth.header.frame_id
                and (info.width, info.height) == (depth.width, depth.height)):
            self.queue(image, *packet, native=(depth, info, self.extrinsic))

    def on_depth_info(self, info):
        self.depth_info = info

    def on_extrinsic(self, msg):
        matrix = np.eye(4)
        matrix[:3, :3] = np.asarray(msg.rotation).reshape((3, 3), order='F')
        matrix[:3, 3] = msg.translation
        try:
            self.extrinsic = checked_transform(matrix)
        except ValueError:
            self.extrinsic = None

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
        self.enabled, self.locked = enabled, status.get('visual_locked_id')

    def queue(self, image, info, metadata=None, *, native):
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
                    self.get_logger().warning(f'相机曝光时间不可用：{exc}', throttle_duration_sec=2.)
                return
        if self.enabled and stamp > self.last_stamp and (self.pair is None or stamp > self.pair[0]):
            self.pair = stamp, image, info, native
            if getattr(self, 'process_on_arrival', False):
                self.process()

    def process(self):
        if self.pair is None:
            return
        stamp, image, info, native = self.pair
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
            depth, depth_info, extrinsic = native
            dk, dd = camera_intrinsics(depth_info)
            dc = Camera(depth.width, depth.height, dk, dd)
            if depth.encoding not in ('16UC1', '32FC1'):
                raise ValueError('深度图编码无效')
            metres = self.bridge.imgmsg_to_cv2(depth).astype(np.float32)
            if depth.encoding == '16UC1':
                metres *= .001
            self.processor.detect(stamp, info, gray, camera, metres, dc, extrinsic, self.locked)
        except (CvBridgeError, ValueError, cv2.error) as exc:
            self.get_logger().warning(f'RGB-D 图像无效：{exc}', throttle_duration_sec=2.)
            return


def run(cfg=None, observe=False, chess=False):
    rclpy.init(args=[] if observe else None)
    cv2.setNumThreads(2)
    node = ArucoSource(cfg, observe, chess)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    run()
