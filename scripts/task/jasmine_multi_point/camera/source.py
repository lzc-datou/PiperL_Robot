"""Native RealSense subscriptions. All six streams and the static extrinsic share one owner."""

from collections import deque

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from realsense2_camera_msgs.msg import Extrinsics, Metadata
from realsense2_camera_msgs.srv import DeviceInfo
from sensor_msgs.msg import CameraInfo, Image

from .configuration import SIM_CAMERA
from .rgbd import ExposurePair, ns, optics_from, optics_snapshot

CHANNELS = (
    'color/image_raw',
    'color/camera_info',
    'color/metadata',
    'depth/image_rect_raw',
    'depth/camera_info',
    'depth/metadata',
    'extrinsics/depth_to_color',
)


def identity(publishers, camera):
    owner = tuple(reversed(camera.rsplit('/', 1)))
    gids = []
    for endpoints in publishers:
        if len(endpoints) != 1:
            raise ValueError('waiting_for_single_d405_source')
        item = endpoints[0]
        if (item.node_name, item.node_namespace) != owner:
            raise ValueError('unexpected_camera_source')
        gids.append(bytes(item.endpoint_gid))
    return tuple(gids)


def check_device(settings, response):
    serial = response.serial_number
    expected = settings['camera_serial'] or settings['handeye'].get('serial')
    fixture = settings['mode'] == 'sim'
    if (
        fixture != (settings['limits']['camera_topic'] == SIM_CAMERA)
        or (fixture and (response.device_name, serial) != ('rgbd_fixture', 'fixture'))
        or (not fixture and ('d405' not in response.device_name.lower() or not serial.isdecimal()))
        or expected
        and expected != serial
    ):
        raise ValueError('D405 设备型号或序列号不匹配')
    return serial


class Source:
    def __init__(self, node, settings, session, ready, error):
        self.node, self.settings, self.session = node, settings, session
        self.cfg, self.ready, self.error = settings['limits'], ready, error
        base = self.cfg['camera_topic']
        self.topics = [base + '/' + name for name in CHANNELS]
        self.groups = ({}, {})
        self.complete = (deque(maxlen=5), deque(maxlen=5))
        self.gids = self.extrinsic = self.optics = self.serial = self.request = None
        self.blocked = False
        self.client = node.create_client(DeviceInfo, base + '/device_info')
        self.reason = 'waiting_for_rgbd'
        self.readers = [self.subscribe(i, qos_profile_sensor_data) for i in range(6)]
        self.reliable = []
        node.create_subscription(
            Extrinsics,
            self.topics[6],
            self.on_extrinsic,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        node.create_timer(0.20, self.sources)

    def subscribe(self, i, qos):
        return self.node.create_subscription(
            (Image, CameraInfo, Metadata)[i % 3], self.topics[i], self.callback(i), qos
        )

    def sources(self):
        if self.blocked:
            return
        try:
            endpoints = [self.node.get_publishers_info_by_topic(t) for t in self.topics]
            owner = identity(endpoints, self.cfg['camera_topic'])
            if self.gids is None:
                self.gids = owner
                # Repair dropped fragments of large images where supported. Change
                # readers before requesting the serial, never during acquisition.
                for i, pubs in enumerate(endpoints[:6]):
                    if pubs[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE:
                        self.node.destroy_subscription(self.readers[i])
                        self.readers[i] = self.subscribe(
                            i, QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)
                        )
                        self.reliable.append(i)
            if self.gids != owner:
                raise ValueError('camera_publisher_changed')
            if not self.serial:
                if self.request is None and self.client.service_is_ready():
                    self.request = self.client.call_async(DeviceInfo.Request())
                elif self.request is not None and self.request.done():
                    self.serial = check_device(self.settings, self.request.result())
                    print('D405', self.serial, self.session, flush=True)
                self.reason = 'waiting_for_device_info'
        except (ValueError, RuntimeError) as exc:
            self.reason = str(exc)
            if self.gids is not None:
                self.blocked = True
                self.error(self.reason, fatal=True)

    def on_extrinsic(self, msg):
        if self.extrinsic is not None and (
            list(msg.rotation) != list(self.extrinsic.rotation)
            or list(msg.translation) != list(self.extrinsic.translation)
        ):
            self.blocked = True
            self.error('depth_color_extrinsic_changed', fatal=True)
            return
        self.extrinsic = msg

    def callback(self, index):
        stream, part = divmod(index, 3)

        def receive(message):
            if self.blocked or not self.serial or self.extrinsic is None:
                return
            try:
                group = self.groups[stream]
                stamp = ns(message)
                messages = group.setdefault(stamp, [None] * 3)
                if messages[part] is not None:
                    raise ValueError('duplicate_stream_message')
                messages[part] = message
                while len(group) > 8:
                    group.pop(next(iter(group)))
                if all(m is not None for m in messages):
                    group.pop(stamp)
                    self.complete[stream].append((stamp, messages))
                    self.match()
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self.reason = str(exc)
                self.error(self.reason, fatal=self.blocked)

        return receive

    def match(self):
        left, right = self.complete
        while left and right:
            dt = left[0][0] - right[0][0]
            if abs(dt) > self.cfg['rgbd_slop_s'] * 1e9:
                (left if dt < 0 else right).popleft()
                continue
            pair = (left.popleft()[1], right.popleft()[1])
            spec = optics_snapshot(self.settings, pair[0][1], pair[1][1], self.extrinsic, self.serial)
            if self.optics is None:
                self.snapshot = spec
                self.optics = optics_from(spec, self.settings)
                self.exposures = ExposurePair(
                    self.session,
                    self.cfg,
                    self.optics,
                    hardware_clock=self.settings.get('hardware_exposure_clock', False),
                )
            elif spec != self.snapshot:
                self.blocked = True
                raise ValueError('intrinsics_changed')
            stamps, timing = self.exposures.read(pair, self.node.get_clock().now().nanoseconds)
            self.reason = ''
            self.ready(pair[0][0], pair[1][0], stamps, timing)
