"""Exposure-matched RGB PnP or native RGB-D source for board preview and visual Servo."""
import json
import os
import time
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
from .aruco import PREVIEW_TOPIC, SquareDetector, aruco_settings, frame_topic, short_exposure
from .geometry import POSE_TOPIC, SIM_FRAME, SIM_TOPIC, settings, uses_joint_qp
from .pnp import ObservationWindow
from .pnp_workers import DiagnosticWriter, PreviewWorker


class DepthRayCamera(Camera):
    """Cache only optics. Every sample still uses the current native depth."""
    def __post_init__(self):
        super().__post_init__()
        y, x = np.indices((self.height, self.width), dtype=np.int32)
        rays = super().rays(np.stack((x, y), axis=-1))
        object.__setattr__(self, '_grid', rays.reshape(self.height, self.width, 3))

    def rays(self, pixels):
        pixels = np.asarray(pixels).reshape(-1, 2)
        if pixels.dtype.kind in 'iu' and len(pixels):
            x, y = pixels.T
            if x.min() >= 0 and y.min() >= 0 and x.max() < self.width and y.max() < self.height:
                return self._grid[y, x]
        return super().rays(pixels)


def camera_from_info(info, cache, stream):
    key = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
    if stream not in cache or cache[stream][0] != key:
        k, d = camera_intrinsics(info)
        cls = DepthRayCamera if stream == 'depth' and info.width*info.height <= 640*480 else Camera
        cache[stream] = key, cls(info.width, info.height, k.copy(), d.copy())
    return cache[stream][1]


def marker_message(board, area, center_distance, *, corner_rays=None):
    full = isinstance(board, Board)
    # Centre-only depth still gives the observed image footprint. Approximate
    # corner ranges with centre depth for short-horizon visibility prediction.
    corners = board.corners if full else (corner_rays*board.center[2] if corner_rays is not None else np.zeros((4, 3)))
    return ArucoMarker(id=board.id, center=board.center.tolist(),
                       reprojection_px=float(board.reprojection_px or 0.) if full else 0.,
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
        self.rgb_only = not chess and cfg.get('pose_source') == 'rgb_pnp'
        self.async_preview = self.rgb_only and not sim and not observe
        self.worker = self.diagnostic_log = None
        self.observation_window = ObservationWindow(cfg['distance_m']) if self.rgb_only and observe else None
        self.detector = None if chess else SquareDetector(
            options, refine_normal=cfg.get('aruco_refine_normal', False), fit_edges=uses_joint_qp(cfg),
            predict_roi=bool(self.async_preview and cfg.get('movej_candidate') and cfg.get('pnp_roi')),
            verify_clutter=bool(cfg.get('movej_candidate') and not sim and not observe),
            pnp_solver=cfg['pnp_solver'] if self.rgb_only else None,
            max_rms_px=cfg.get('aruco', {}).get('max_reprojection_px', 1.))
        self.frame = SIM_FRAME if sim else cfg['frame']
        topic = (SIM_TOPIC if sim else POSE_TOPIC) if chess else (
            '/piper_servo/vision/aruco_observe' if observe else frame_topic(cfg))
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
        if (gray.shape != (camera.height, camera.width)
                or (not self.rgb_only and (dc is None or metres is None or metres.shape != (dc.height, dc.width)))
                or info.header.frame_id != self.frame):
            raise ValueError('RGB-D 尺寸或坐标系不匹配')
        start = time.monotonic_ns()
        if self.chess:
            quads, valid = chessboard_depth(gray, self.pattern, stamp*1e-9, camera, metres, dc, extrinsic, self.search, allow_center=True)
        else:
            exposure = getattr(self.node, 'frame_metadata', {}).get('actual_exposure')
            quads, valid = self.detector.detect(gray, camera, stamp*1e-9, metres, dc, extrinsic,
                                                locked=locked, allow_roi=short_exposure(exposure))
        if not 0 <= self.node.get_clock().now().nanoseconds-stamp <= self.max_age_ns:
            return
        detected = time.monotonic_ns()
        key = (info.width, info.height, tuple(info.k), tuple(info.d), info.distortion_model)
        if key != self.projection_key:
            if self.observation_window is not None:
                self.observation_window.frames.clear()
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
        published = time.monotonic_ns()
        if self.rgb_only:
            diag = dict(self.detector.diagnostics, ids=ids, locked=locked)
            diag['exposure_to_result_ms'] = (self.node.get_clock().now().nanoseconds-stamp)*1.e-6
            stages = diag.setdefault('stages_ms', {})
            stages.update(detect=(detected-start)*1.e-6, result_publish=(published-detected)*1.e-6)
        if self.observe:
            if self.rgb_only:
                values = {i: (np.round(b.center*1000, 2).tolist(), round(b.reprojection_px, 3))
                          for i, (b, _, _) in valid.items()}
                self.node.get_logger().info(
                    f'PnP · {self.detector.diagnostics["reason"]} · 检出 {ids} · 中心 XYZ (mm) 与重投影 RMS (px) {values}', throttle_duration_sec=.35)
                result = self.observation_window.add(next(iter(valid.values()))[0] if valid else None)
                if result is not None:
                    summary = {key: round(value, 3) if isinstance(value, float) else value
                               for key, value in result.items()}
                    self.node.get_logger().info(f'PnP 只读 150 帧 · 相机系离散度（需相机与码均固定） {summary}')
            else:
                self.node.get_logger().info(
                    f'{self.dictionary} · 识别 {ids} · 有效深度(m) '
                    f'{ {i: round(value[0].center[2], 3) for i, value in valid.items()} }',
                    throttle_duration_sec=0.35)
        outputs = [pub for pub in (self.preview, self.display) if pub is not None and pub.get_subscription_count()]
        if outputs:
            # Snapshot the current exposure before the next callback updates the detector.
            status = {k: diag[k] for k in ('reason', 'corners', 'search') if k in diag} if self.rgb_only else {}
            depths = {key: value[0].center[2] for key, value in valid.items()}
            frame = (gray.copy() if self.async_preview else gray, header, quads, depths, locked, status, outputs)
            if self.async_preview:
                if self.worker is None:
                    self.worker = PreviewWorker(self.draw_preview, self.node.get_logger().warning)
                self.worker.submit(frame)
                stages['preview_submit'] = (time.monotonic_ns()-published)*1.e-6
            else:
                self.draw_preview(frame)
        if self.rgb_only:
            return diag

    def close(self):
        if self.worker is not None:
            self.worker.close()
        if self.detector is not None:
            self.detector.close()

    def draw_preview(self, frame, wait_ms=0., replaced=0):
        gray, header, quads, depths, locked, status, outputs = frame
        start = time.monotonic_ns()
        image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for marker_id, pixels in quads:
            points = pixels.round().astype('int32')
            color = (70, 230, 70) if marker_id == locked and marker_id in depths else (0, 190, 255)
            cv2.polylines(image, [points], True, color, 2)
            label = str(marker_id)
            if marker_id in depths:
                label += f'  {depths[marker_id]:.3f} m'
            cv2.putText(image, label, tuple(points[0]), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
        if self.rgb_only:
            label = status['reason'] if not depths or locked is None or locked in depths else 'wrong_id'
            detail = label+' / '+status.get('corners', status['search'])
            cv2.putText(image, detail, (12, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        .65, (70, 230, 70) if label == 'ok' else (0, 150, 255), 2)
        elif not quads:
            cv2.putText(image, 'ArUco: waiting', (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 190, 255), 2)
        drawn = time.monotonic_ns()
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        msg.header = header
        encoded = time.monotonic_ns()
        for pub in outputs:
            pub.publish(msg)
        if self.diagnostic_log is not None:
            end = time.monotonic_ns()
            stamp = header.stamp.sec*10**9+header.stamp.nanosec
            self.diagnostic_log.enqueue(dict(stamp_ns=stamp, published_mono_ns=end, replaced=replaced,
                stages_ms=dict(wait=wait_ms, draw=(drawn-start)*1.e-6, encode=(encoded-drawn)*1.e-6,
                               publish=(end-encoded)*1.e-6)), preview=True)


class ArucoSource(Node):
    def __init__(self, config=None, observe=False, chess=False, simulated=None):
        super().__init__('depth_chessboard' if chess else 'visual_aruco')
        self.chess = chess
        cfg = config if config is not None else settings(self.declare_parameter('visual_config', '').value)
        sim = self.declare_parameter('simulated_camera', False).value if simulated is None else simulated
        self.sim = sim
        self.recorder = self.diagnostic_log = self.samples = None
        self.process_on_arrival = uses_joint_qp(cfg)
        if self.process_on_arrival:
            # Parallelize the three full-resolution ArUco threshold windows.
            cv2.setNumThreads(3 if cfg.get('pose_source') == 'rgb_pnp' and not sim else 1)
        direct = not (observe or chess) and cfg.get('joint_solver') == 'unified'
        display = self.create_publisher(Image, PREVIEW_TOPIC, qos_profile_sensor_data) if direct else None
        self.processor = RGBDProcessor(self, cfg, chess=chess, sim=sim, observe=observe, display=display)
        self.frame = self.processor.frame
        color = '/piper_servo/sim/camera/color' if sim else cfg['color_topic']
        self.max_age_ns = int(cfg['max_age_s']*1e9)
        self.bridge = CvBridge()
        self.capture_timings = []
        self.capture_clock = None if sim else CaptureClock()
        self.optics = {}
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
        if self.processor.rgb_only:
            # Colour metadata and intrinsics are still matched exactly. No
            # subscription or wait for depth, including its CameraInfo and TF.
            self.sync.registerCallback(self.queue)
        else:
            self.subscribe_depth(color, sim)
        if not observe and not chess:
            self.create_subscription(String, '/piper_servo/status', self.status, 1)
        self.enabled = self.enabled or chess
        if direct and not sim and self.processor.rgb_only:
            directory = self.declare_parameter('pnp_log_dir', '').value
            if directory:
                from pathlib import Path
                self.processor.diagnostic_log = self.diagnostic_log = DiagnosticWriter(Path(directory))
                if cfg.get('movej_candidate') and os.environ.get('PIPERL_SAMPLE_PNP') == '1':
                    from .pnp_capture import TrackingSamples
                    self.samples = TrackingSamples(directory)
                    self.get_logger().info(f'PnP 灰度采样目录 {self.samples.path}')
        if observe and cfg.get('capture_pnp'):
            from .pnp_capture import Recorder
            from .pnp_window import CaptureWindow
            self.viewer = CaptureWindow()
            self.recorder = Recorder()
        if not self.process_on_arrival:
            self.create_timer(.01, self.process)

    def subscribe_depth(self, color, sim):
        # Keep metadata and intrinsics exact; only colour versus native depth may skew.
        base = color.rsplit('/', 1)[0]
        self.depth_info = None
        self.extrinsic = np.eye(4) if sim else None
        if not sim:
            from realsense2_camera_msgs.msg import Extrinsics
            self.create_subscription(Extrinsics, base+'/extrinsics/depth_to_color', self.on_extrinsic,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(CameraInfo, base+'/depth/camera_info', self.on_depth_info, qos_profile_sensor_data)
        # Limit only DDS image backlog. Keep the exposure synchronizers and
        # their metadata history intact for out-of-order arrivals.
        depth_qos = (QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                     if self.process_on_arrival and not sim else qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, base+'/depth/image_rect_raw', qos_profile=depth_qos)
        self.metadata_packets = {}
        self.colour_keys = SimpleFilter()
        self.sync.registerCallback(self.colour_packet)
        self.rgbd = ApproximateTimeSynchronizer([self.colour_keys, self.depth_sub], 6, .012)
        self.rgbd.registerCallback(self.rgbd_packet)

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
        # Build at camera startup, before the first accepted tracking pair.
        # Never reuse an earlier calibration if its replacement is malformed.
        try:
            camera_from_info(info, self.optics, 'depth')
        except (ValueError, cv2.error) as exc:
            self.depth_info = None
            self.get_logger().warning(f'无效深度内参：{exc}', throttle_duration_sec=2.)
            return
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
                                                   QoSProfile(depth=1 if self.process_on_arrival and not self.sim else 2,
                                                              reliability=policy))
            self.reliability = policy

    def status(self, msg):
        status = json.loads(msg.data)
        enabled = status.get('visual_target_type') == 'aruco'
        if enabled != self.enabled:
            self.pair = None
        if self.processor.rgb_only and (enabled != self.enabled or self.locked != status.get('visual_locked_id')):
            self.processor.detector.reset()
        self.enabled, self.locked = enabled, status.get('visual_locked_id')

    def queue(self, image, info, metadata=None, *, native=None):
        if image.header.frame_id != self.frame or info.header.frame_id != self.frame:
            return
        stamp = image.header.stamp.sec*10**9 + image.header.stamp.nanosec
        if metadata is not None:
            if metadata.header.frame_id != self.frame:
                return
            try:
                data = json.loads(metadata.json_data)
                stamp = self.capture_clock.stamp(data, self.get_clock().now().nanoseconds)
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                if self.enabled:
                    self.get_logger().warning(f'相机曝光时间不可用：{exc}', throttle_duration_sec=2.)
                return
        if getattr(self, 'recorder', None) is not None:
            if not self.recorder.ready:
                return
            if self.count_publishers(self.raw_topic) > 1:
                raise RuntimeError('存在多个同名图像源，停止采集')
            camera = camera_from_info(info, self.optics, 'color')
            rgb = self.bridge.imgmsg_to_cv2(image, 'rgb8')
            self.recorder.last_rx = time.monotonic()
            if self.viewer.armed:
                self.recorder.add(stamp, self.key(image), rgb, camera, data)
            self.viewer.display(rgb, data, self.recorder.started, self.recorder.count)
            return
        if self.enabled and stamp > self.last_stamp and (self.pair is None or stamp > self.pair[0]):
            self.frame_metadata = data if metadata is not None else {}
            self.pair = stamp, image, info, native
            if getattr(self, 'process_on_arrival', False):
                self.process()

    def process(self):
        if self.pair is None:
            return
        stamp, image, info, native = self.pair
        self.pair = None
        self.last_stamp = stamp
        age_ns = self.get_clock().now().nanoseconds-stamp
        if not 0 <= age_ns <= self.max_age_ns:
            self.log_frame(stamp, info, age_ns, 0., {'reason': 'stale_input'})
            return
        started = time.monotonic_ns()
        try:
            if (info.width, info.height) != (image.width, image.height):
                raise ValueError('彩色图和内参尺寸不匹配')
            camera = camera_from_info(info, self.optics, 'color')
            gray = self.bridge.imgmsg_to_cv2(image, 'mono8')
            if self.processor.rgb_only:
                metres = dc = extrinsic = None
            else:
                depth, depth_info, extrinsic = native
                dc = camera_from_info(depth_info, self.optics, 'depth')
                if depth.encoding not in ('16UC1', '32FC1'):
                    raise ValueError('深度图编码无效')
                metres = self.bridge.imgmsg_to_cv2(depth).astype(np.float32, copy=False)
                if depth.encoding == '16UC1':
                    metres *= .001
            converted = time.monotonic_ns()
            diag = self.processor.detect(stamp, info, gray, camera, metres, dc, extrinsic, self.locked)
            if diag:
                diag.setdefault('stages_ms', {})['convert'] = (converted-started)*1.e-6
            if getattr(self, 'diagnostic_log', None):
                self.log_frame(stamp, info, age_ns, (time.monotonic_ns()-started)*1e-6,
                               diag or {'reason': 'stale_output'})
            if self.process_on_arrival and not self.sim:
                self.capture_timings.append((age_ns, time.monotonic_ns()-started,
                                             self.frame_metadata.get('actual_exposure'),
                                             (diag or {}).get('reason') == 'ok'))
                if len(self.capture_timings) == 150:
                    pair, processing = np.percentile([x[:2] for x in self.capture_timings], [50, 95], axis=0).T/1e6
                    exposures = [x[2] for x in self.capture_timings if isinstance(x[2], (int, float)) and x[2] > 0]
                    detail = ''
                    if self.processor.rgb_only:
                        exposure = f'{np.median(exposures)*.001:.3f} ms' if exposures else '无数据'
                        detail = f'，实测曝光中位数 {exposure}，有效位姿 {sum(x[3] for x in self.capture_timings)}/150'
                    self.capture_timings.clear()
                    source = 'RGB PnP' if self.processor.rgb_only else 'RGB-D'
                    self.get_logger().info(
                        f'{source} 150 帧 P50/P95 ms，曝光至配对 {pair[0]:.2f}/{pair[1]:.2f}，'
                        f'图像处理回调 {processing[0]:.2f}/{processing[1]:.2f}{detail}')
            if self.samples is not None and not self.samples.error:
                self.samples.add(stamp, self.key(image), gray, camera, self.frame_metadata,
                                 self.locked, diag or {'reason': 'stale_output'})
                if self.samples.error:
                    self.get_logger().warning(f'图片采样已停止 {self.samples.error}')
        except (CvBridgeError, ValueError, cv2.error) as exc:
            self.log_frame(stamp, info, age_ns, (time.monotonic_ns()-started)*1e-6,
                           {'reason': 'input_error', 'detail': str(exc)})
            self.get_logger().warning(f'视觉图像无效：{exc}', throttle_duration_sec=2.)
            return

    def log_frame(self, stamp, info, age_ns, ms, diagnostic):
        if not getattr(self, 'diagnostic_log', None):
            return
        meta = self.frame_metadata
        row = dict(diagnostic, stamp_ns=stamp, age_ms=age_ns*1e-6, processing_ms=ms,
                   width=info.width, height=info.height, frame_number=meta.get('frame_number'),
                   exposure_us=meta.get('actual_exposure'), gain=meta.get('gain_level', meta.get('gain')))
        if isinstance(self.diagnostic_log, DiagnosticWriter):
            writer = self.diagnostic_log
            writer.enqueue(row)
            if writer.error or writer.dropped:
                self.get_logger().warning(f'PnP 诊断丢弃 {writer.dropped}，错误 {writer.errors} {writer.error or ""}',
                                          throttle_duration_sec=5.)
            return
        try:
            self.diagnostic_log.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().warning(f'PnP 诊断写入失败 {exc}', throttle_duration_sec=5.)


def run(cfg=None, observe=False, chess=False):
    rclpy.init(args=[] if observe else None)
    cv2.setNumThreads(2)
    node = ArucoSource(cfg, observe, chess)
    try:
        if node.recorder is None:
            rclpy.spin(node)
        else:
            from .pnp_capture import camera_session
            with camera_session(node, cfg['start_camera'], cfg['short_exposure']) as camera:
                while rclpy.ok() and node.viewer.alive() and not node.recorder.done():
                    if camera is not None and camera.poll() is not None:
                        raise RuntimeError('本次相机进程已退出，请查看采集目录中的 camera.log')
                    rclpy.spin_once(node, timeout_sec=.02)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.processor.close()
        worker = node.processor.worker
        if worker is not None:
            print(f'PnP 预览发布 {worker.published}，覆盖 {worker.replaced}，失败 {worker.failed}', flush=True)
        if node.samples is not None:
            node.samples.close()
        if node.diagnostic_log is not None:
            writer = node.diagnostic_log
            writer.close()
            print(f'PnP 诊断 {writer.written} 行，丢弃 {writer.dropped}，错误 {writer.errors}，'
                  f'后台编码与写入平均 {writer.write_ns*1.e-6/max(1, writer.written):.3f} ms/行', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
        if node.recorder is not None:
            node.viewer.close()
            node.recorder.close()


if __name__ == '__main__':
    run()
