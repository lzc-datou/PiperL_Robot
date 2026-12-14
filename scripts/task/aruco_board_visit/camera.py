"""Independently receive global images and local D405 RGB-D exposures."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import time

import cv2
import message_filters
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from scripts.tools.handeye_calibration.quality import checked_transform
from .perception import Camera, Detector, depth_array


def stamp_ns(message):
    header = message.header.stamp
    return header.sec*1_000_000_000+header.nanosec


def camera_model(info):
    if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
        raise ValueError(f'不支持相机畸变模型 {info.distortion_model}')
    return Camera(info.width, info.height, np.asarray(info.k).reshape(3, 3), np.asarray(info.d))


def gray_image(message):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(message.encoding)
    if channels is None or message.step < message.width*channels or len(message.data) < message.height*message.step:
        raise ValueError('彩色图编码或步长无效')
    image = np.ndarray((message.height, message.width, channels), np.uint8, bytes(message.data),
                       strides=(message.step, channels, 1))
    if channels == 1:
        return image[:, :, 0].copy()
    conversion = dict(rgb8=cv2.COLOR_RGB2GRAY, bgr8=cv2.COLOR_BGR2GRAY,
                      rgba8=cv2.COLOR_RGBA2GRAY, bgra8=cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(image, conversion[message.encoding])


class LatestDetection:
    def __init__(self, node, config, on_result, camera_name):
        self.node, self.config, self.on_result = node, config, on_result
        cv2.setNumThreads(1)
        self.detector = Detector(config)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix=camera_name)
        self.future = self.latest = self.color_info = self.color_model = None
        self.received = 0.
        self.reason = ''
        self.source_ok = True
        node.create_timer(.01, self.poll)

    def on_color_info(self, msg):
        self.color_info = msg

    def poll(self):
        result = None
        if self.future is not None and self.future.done():
            future, self.future = self.future, None
            try:
                result = future.result()
            except (ValueError, cv2.error) as exc:
                self.reason = str(exc)
        if self.latest is not None and self.future is None:
            packet, self.latest = self.latest, None
            self.future = self.worker.submit(self.process, *packet)
        if result is not None and self.source_ok:
            self.on_result(*result)

    def close(self):
        self.worker.shutdown(wait=False, cancel_futures=True)


class GlobalCamera(LatestDetection):
    def __init__(self, node, config, on_result):
        self.options = options = config['global_camera']
        self.pending_images = deque(maxlen=12)
        self.depth = None
        super().__init__(node, config, on_result, 'aruco_global')
        self.reason = '等候全局相机图像与内参'
        node.create_subscription(Image, options['image_topic'], self.on_image, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, options['info_topic'], self.on_color_info, qos_profile_sensor_data)
        if options['aligned_depth_topic']:
            node.create_subscription(Image, options['aligned_depth_topic'], self.on_depth, qos_profile_sensor_data)

    def on_image(self, image):
        self.pending_images.append((image, time.monotonic()))

    def on_depth(self, image):
        self.depth = image

    def poll(self):
        if self.pending_images and self.color_info is not None:
            slop = self.config['rgbd_slop_s']
            depth = self.depth
            now = time.monotonic()
            # Prefer the newest usable exposure and preserve later frames still awaiting depth.
            for index in reversed(range(len(self.pending_images))):
                image, received = self.pending_images[index]
                paired = (depth is not None and abs(stamp_ns(image)-stamp_ns(depth)) <= slop*1e9
                          and depth.header.frame_id == image.header.frame_id
                          and (depth.width, depth.height) == (image.width, image.height))
                if self.options['aligned_depth_topic'] and not paired and now-received < slop:
                    continue
                for _ in range(index+1):
                    self.pending_images.popleft()
                try:
                    info = self.color_info
                    if image.header.frame_id != self.options['frame_id'] or info.header.frame_id != image.header.frame_id:
                        raise ValueError('全局图像与内参的光学坐标系不一致')
                    if (image.width, image.height) != (info.width, info.height):
                        raise ValueError('全局图像与内参分辨率不一致')
                    stamp = stamp_ns(image)
                    age = self.node.get_clock().now().nanoseconds-stamp
                    if stamp <= 0 or not 0 <= age <= self.config['vision_timeout_s']*1e9:
                        raise ValueError('全局图像时间戳无效或已过期')
                    self.color_model = camera_model(info)
                    self.latest = image, self.color_model, stamp*1e-9, depth if paired else None
                    self.received, self.reason = time.monotonic(), ''
                except ValueError as exc:
                    self.reason = str(exc)
                break
        super().poll()

    def process(self, image, camera, stamp, depth):
        array = None
        if depth is not None:
            try:
                array = depth_array(depth.data, depth.height, depth.width, depth.step,
                                    depth.encoding, depth.is_bigendian, self.options['depth_scale_m'])
            except ValueError:
                raise ValueError('全局对齐深度无效')
        return stamp, *self.detector.coarse(gray_image(image), camera, stamp, array)


class RealSense(LatestDetection):
    def __init__(self, node, config, on_result, on_coarse=None, need_coarse=lambda: True):
        from realsense2_camera_msgs.msg import Extrinsics, Metadata
        from scripts.tools.handeye_calibration.chessboard import CaptureClock
        self.on_coarse = on_coarse
        self.need_coarse = need_coarse
        self.color_count = self.depth_count = self.meta_count = 0
        self.paired = self.overwritten = self.completed = 0
        self.last_report = time.monotonic()

        def deliver(stamp, local, coarse):
            if coarse is not None:
                on_coarse(stamp, *coarse)
            self.completed += 1
            now = time.monotonic()
            if now-self.last_report >= 1.:
                node.event('rgbd_pipeline', color=self.color_count, depth=self.depth_count, metadata=self.meta_count,
                           pairs=self.paired, overwritten=self.overwritten,
                           completed=self.completed, window_s=now-self.last_report)
                self.color_count = self.depth_count = self.meta_count = 0
                self.paired = self.overwritten = self.completed = 0
                self.last_report = now
            on_result(stamp, *local)

        super().__init__(node, config, deliver, 'aruco_local')
        self.capture_clock = CaptureClock()
        self.depth_info = self.extrinsic = None
        self.reason = '等候 D405 彩色、深度与元数据'
        self.pairs, self.metadata = {}, {}
        base = config['camera_topic'].rstrip('/')
        self.topics = [base+'/color/image_raw', base+'/depth/image_rect_raw', base+'/color/metadata']
        color = message_filters.Subscriber(node, Image, self.topics[0], qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(node, Image, self.topics[1], qos_profile=qos_profile_sensor_data)
        color.registerCallback(self.count_color)
        depth.registerCallback(self.count_depth)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 6, config['rgbd_slop_s'])
        self.sync.registerCallback(self.pair)
        node.create_subscription(Metadata, self.topics[2], self.on_metadata, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, base+'/color/camera_info', self.on_color_info, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, base+'/depth/camera_info', self.on_depth_info, qos_profile_sensor_data)
        profile = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Extrinsics, base+'/extrinsics/depth_to_color', self.on_extrinsic, profile)
        self.sources = None
        self.source_ok = False
        node.create_timer(.25, self.check_source)

    def check_source(self):
        publishers = [self.node.get_publishers_info_by_topic(topic) for topic in self.topics]
        if not all(len(items) == 1 for items in publishers):
            self.source_ok = False
        else:
            sources = [(items[0].node_name, items[0].node_namespace, bytes(items[0].endpoint_gid))
                       for items in publishers]
            same_node = all(src[:2] == sources[0][:2] for src in sources)
            if same_node and self.sources is None:
                self.sources = sources
            self.source_ok = same_node and sources == self.sources
        if not self.source_ok:
            self.reason = 'D405 彩色、深度和元数据需来自同一相机，且运行中来源固定'

    def on_depth_info(self, msg):
        self.depth_info = msg

    def on_extrinsic(self, msg):
        transform = np.eye(4)
        transform[:3, :3] = np.asarray(msg.rotation).reshape((3, 3), order='F')
        transform[:3, 3] = msg.translation
        try:
            self.extrinsic = checked_transform(transform)
        except ValueError as exc:
            self.extrinsic = None
            self.reason = str(exc)

    def count_color(self, _):
        self.color_count += 1

    def count_depth(self, _):
        self.depth_count += 1

    def pair(self, color, depth):
        self.paired += 1
        key = stamp_ns(color)
        self.pairs[key] = color, depth
        self.collect(key)

    def on_metadata(self, msg):
        self.meta_count += 1
        key = stamp_ns(msg)
        self.metadata[key] = msg
        self.collect(key)

    def collect(self, key):
        if key in self.pairs and key in self.metadata:
            color, depth = self.pairs.pop(key)
            meta = self.metadata.pop(key)
            try:
                if (not self.source_ok or self.color_info is None or self.depth_info is None
                        or self.extrinsic is None):
                    return
                frame = self.config['camera_frame']
                if color.header.frame_id != frame or self.color_info.header.frame_id != frame or meta.header.frame_id != frame:
                    raise ValueError('D405 彩色光学坐标系与手眼配置不一致')
                if depth.header.frame_id != self.depth_info.header.frame_id:
                    raise ValueError('深度图与 CameraInfo 坐标系不一致')
                for image, info in ((color, self.color_info), (depth, self.depth_info)):
                    if (image.width, image.height) != (info.width, info.height):
                        raise ValueError('图像与 CameraInfo 分辨率不一致')
                now = self.node.get_clock().now().nanoseconds
                exposure = self.capture_clock.stamp(json.loads(meta.json_data), now)
                if now-exposure > self.config['vision_timeout_s']*1e9:
                    raise ValueError('D405 曝光已过期')
                self.color_model = camera_model(self.color_info)
                self.overwritten += int(self.latest is not None)
                self.latest = (color, depth, self.color_model, camera_model(self.depth_info),
                               self.extrinsic, exposure*1e-9, self.need_coarse())
                self.received = time.monotonic()
                self.reason = ''
            except (KeyError, ValueError, TypeError) as exc:
                self.reason = str(exc)
        for pending in (self.pairs, self.metadata):
            while len(pending) > 12:
                pending.pop(next(iter(pending)))

    def process(self, color, depth, camera, depth_camera, extrinsic, stamp, enable_coarse=True):
        depth_m = depth_array(depth.data, depth.height, depth.width, depth.step,
                              depth.encoding, depth.is_bigendian, self.config['depth_scale_m'])
        gray = gray_image(color)
        corners = self.detector.detect_corners(gray)
        local = self.detector.detect(gray, depth_m, camera, depth_camera, extrinsic, stamp, corners=corners)
        coarse = (self.detector.coarse(gray, camera, stamp, corners=corners,
                                      measured_boards={board.id: board for board in local[0]})
                  if self.on_coarse and enable_coarse else None)
        return stamp, local, coarse
