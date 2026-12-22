"""Native D405 message checks without a ROS graph, CAN or camera."""

import json
import unittest
from types import SimpleNamespace as Record
from unittest.mock import patch

import numpy as np

try:
    from builtin_interfaces.msg import Time
    from realsense2_camera_msgs.msg import Extrinsics, Metadata
    from realsense2_camera_msgs.srv import DeviceInfo
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('Use ROS wrapper with RealSense messages') from exc

from scripts.task.jasmine_multi_point.camera.configuration import SIM_CAMERA, prepare
from scripts.task.jasmine_multi_point.camera.rgbd import ExposurePair, ns, optics_from, optics_snapshot
from scripts.task.jasmine_multi_point.camera.source import CHANNELS, Source, check_device, identity
from scripts.task.jasmine_multi_point.simulation.camera import Optics


def messages(stamp, header_id, camera, index, hw_us, image, encoding):
    head = Header(stamp=stamp, frame_id=header_id)
    image = Image(
        header=head, width=640, height=480, encoding=encoding, step=image.strides[0], data=image.tobytes()
    )
    info = CameraInfo(
        header=head,
        width=640,
        height=480,
        distortion_model='plumb_bob',
        k=camera.matrix.ravel().tolist(),
        d=camera.distortion.ravel().tolist(),
    )
    meta = Metadata(
        header=head,
        json_data=json.dumps(
            dict(
                frame_number=index + 1,
                clock_domain='hardware_clock',
                frame_timestamp=hw_us * 0.001,
                hw_timestamp=hw_us,
                backend_timestamp=ns(image) // 1000 + 500,
                actual_exposure=1000,
                sensor_timestamp=hw_us - 500,
            )
        ),
    )
    return image, info, meta


def sample(i, o, depth_skew_us=0):
    raw = 1_800_000_000_000_000 + i * 40_000
    hw = 1_000_500 + i * 40_000

    def stamp(us):
        s, micro = divmod(us, 1_000_000)
        return Time(sec=s, nanosec=1000 * micro)

    c = messages(stamp(raw), o.frame, o.color, i, hw, np.zeros((480, 640, 3), np.uint8), 'bgr8')
    d = messages(
        stamp(raw + depth_skew_us),
        o.depth_frame,
        o.depth,
        i,
        hw + depth_skew_us,
        np.zeros((480, 640), np.uint16),
        '16UC1',
    )
    return c, d


class CameraMessages(unittest.TestCase):
    def setUp(self):
        self.options = prepare('sim')
        self.o = Optics()
        t = self.o.color_T_depth
        self.ext = Extrinsics(rotation=t[:3, :3].ravel(order='F').tolist(), translation=t[:3, 3].tolist())
        c, d = sample(0, self.o)
        spec = optics_snapshot(self.options, c[1], d[1], self.ext, 'fixture')
        self.sync = ExposurePair('take', self.options['limits'], optics_from(spec, self.options))

    def feed(self, i, skew=0):
        frame = sample(i, self.o, skew)
        return self.sync.read(frame, ns(frame[0][0]) + 60_000_000)

    def test_time_reconstruction(self):
        for i in range(3):
            with self.assertRaisesRegex(ValueError, '时钟'):
                self.feed(i, 1000)
        stamps, timing = self.feed(3, 1000)
        self.assertEqual(stamps[0].serial, 0)
        self.assertEqual(stamps[1].serial, 0)
        self.assertEqual(timing[1]['exposure_ns'] - timing[0]['exposure_ns'], 1_000_000)
        self.assertEqual(timing[0]['exposure_ns'], 1_800_000_000_120_000_000)
        self.assertEqual(self.feed(4)[0][0].serial, 1)
        with self.assertRaisesRegex(ValueError, 'repeated'):
            self.feed(4)

    def test_rgbd_and_timing_disagreement(self):
        with self.assertRaisesRegex(ValueError, 'rgbd_skew'):
            self.feed(0, 12_001)
        frame = sample(1, self.o)
        now = ns(frame[0][0]) + 50_000_000
        frame[0][2].header.frame_id = 'wrong'
        with self.assertRaisesRegex(ValueError, 'unmatched'):
            self.sync.read(frame, now)
        frame = sample(1, self.o)
        with self.assertRaisesRegex(ValueError, 'unmatched_stale_header'):
            self.sync.read(frame, now + 300_000_000)
        with self.assertRaisesRegex(ValueError, 'unmatched_future_header'):
            self.sync.read(frame, ns(frame[0][0]) - 1)
        for k, v in [('clock_domain', 'system_time'), ('frame_number', -1), ('frame_timestamp', 0)]:
            c, d = sample(1, self.o)
            c[2].json_data = json.dumps(dict(json.loads(c[2].json_data), **{k: v}))
            with self.subTest(k=k), self.assertRaises(ValueError):
                self.sync.read((c, d), now)

    def test_hardware_clock_lead_requires_fresh_kernel_and_consistent_origin(self):
        self.sync.hardware_clock = True

        def drift(i, lead_us, offset_us=0, age_us=14000):
            c, d = sample(i, self.o)
            now = ns(c[0]) + age_us * 1000
            for messages in (c, d):
                meta = messages[2]
                data = json.loads(meta.json_data)
                for key in ('hw_timestamp', 'sensor_timestamp'):
                    data[key] += lead_us
                data['frame_timestamp'] += lead_us / 1000.0
                meta.json_data = json.dumps(data)
                sec, nanosec = divmod(ns(meta) + (lead_us + offset_us) * 1000, 10**9)
                for msg in messages:
                    msg.header.stamp = Time(sec=sec, nanosec=nanosec)
            return self.sync.read((c, d), now)

        for i in range(3):
            with self.assertRaisesRegex(ValueError, '同步'):
                drift(i, 20000)
        stamps, raw = drift(3, 20003)
        self.assertGreater(raw[0]['header_ns'], raw[0]['exposure_ns'] + 14000000)
        self.assertAlmostEqual(stamps[0].exposure_s, 1800000000.120003, places=5)
        with self.assertRaisesRegex(ValueError, 'hardware_header_discontinuity'):
            drift(4, 20004, offset_us=50000)
        with self.assertRaisesRegex(ValueError, 'stale_kernel_timestamp'):
            drift(5, 20005, age_us=240000)
        with self.assertRaisesRegex(ValueError, 'invalid_kernel_age'):
            drift(6, 20006, age_us=0)

    def test_distinct_device_readouts(self):
        for i in range(3):
            with self.assertRaises(ValueError):
                self.feed(i)
        c, d = sample(3, self.o)
        data = json.loads(d[2].json_data)
        data['sensor_timestamp'] -= 16_000
        d[2].json_data = json.dumps(data)
        with self.assertRaisesRegex(ValueError, 'rgbd_exposure_skew'):
            self.sync.read((c, d), ns(c[0]) + 50_000_000)

    def test_camera_source(self):
        fixture = DeviceInfo.Response(device_name='rgbd_fixture', serial_number='fixture')
        camera = DeviceInfo.Response(device_name='intel_realsense_d405', serial_number='123456789')
        opts = prepare('observe', handeye_dir='20261214_182620_929847', serial='123456789')
        self.assertEqual(check_device(opts, camera), '123456789')
        self.assertEqual(check_device(self.options, fixture), 'fixture')
        for cfg, msg in [
            (opts, fixture),
            (self.options, camera),
            (dict(opts, camera_serial='999999'), camera),
            (opts, DeviceInfo.Response(device_name='D455', serial_number='123456789')),
        ]:
            with self.assertRaises(ValueError):
                check_device(cfg, msg)
        owner = [
            [Record(node_name='synthetic_d405', node_namespace='/jasmine_fixture', endpoint_gid=[i])]
            for i in range(len(CHANNELS))
        ]
        self.assertEqual(len(identity(owner, SIM_CAMERA)), 7)
        with self.assertRaises(ValueError):
            identity(owner, opts['limits']['camera_topic'])
        owner[0] *= 2
        with self.assertRaises(ValueError):
            identity(owner, SIM_CAMERA)

    def test_source_callback_order_and_reconfiguration(self):
        now = Record(nanoseconds=0)
        clock = Record(now=lambda: now)
        callbacks = []
        node = Record(
            create_client=lambda *_: None,
            create_timer=lambda *_: None,
            create_subscription=lambda _, topic, cb, qos: callbacks.append(cb),
            get_clock=lambda: clock,
        )
        ready = []
        errors = []
        source = Source(
            node,
            self.options,
            'take',
            lambda *args: ready.append(args),
            lambda reason, fatal=False: errors.append((reason, fatal)),
        )
        source.serial = 'fixture'
        callbacks[6](self.ext)
        for i in range(5):
            c, d = sample(i, self.o)
            now.nanoseconds = ns(c[0]) + 50_000_000
            if i == 4:
                c[1].k[0] += 1.0
            for k in [1, 3, 5, 2, 4, 0]:
                callbacks[k]((c + d)[k])
        self.assertEqual(len(ready), 1)
        self.assertEqual(len(errors), 4)
        self.assertEqual(errors[-1], ('intrinsics_changed', True))
        self.assertTrue(source.blocked)

    def test_offline_preflight_demands_five_pairs_with_real_depth_payload(self):
        from scripts.task.jasmine_multi_point.camera.device import confirm_device

        def check(broken):
            stream = {}
            exposures = []
            node = Record(destroy_node=lambda: None)

            def construct(_, settings, session, ready, error):
                self.assertEqual(session, 'preflight')
                stream.update(ready=ready, error=error)
                return Record(snapshot={'passed': True}, reason='waiting')

            def spin(*args, **kwargs):
                i = len(exposures)
                exposures.append(i)
                c, d = sample(i, self.o)
                if i != 3 or not broken:
                    d[0].data = np.full((480, 640), 155, dtype=np.uint16).tobytes()
                if i == 3 and broken == 'color':
                    c[0].encoding = 'mono8'
                if i == 6 and broken == 'gap':
                    stream['error']('not usable', fatal=True)
                    return
                try:
                    stream['ready'](c[0], d[0], [Record(exposure_s=10.0 + i * 0.040)], [])
                except ValueError:
                    stream['error']('bad data', fatal=False)
                self.assertLess(i, 10)

            with (
                patch('rclpy.init'),
                patch('rclpy.create_node', return_value=node),
                patch('rclpy.spin_once', side_effect=spin),
                patch('rclpy.try_shutdown') as closed,
                patch('scripts.task.jasmine_multi_point.camera.source.Source', side_effect=construct),
            ):
                if broken == 'gap':
                    with self.assertRaisesRegex(ValueError, '预检未通过'):
                        confirm_device(self.options)
                else:
                    self.assertTrue(confirm_device(self.options)['passed'])
                closed.assert_called_once()
            return len(exposures)

        self.assertEqual(check(None), 5)
        self.assertEqual(check('missing'), 9)
        self.assertEqual(check('color'), 9)
        self.assertEqual(check('gap'), 7)

    def test_changed_extrinsics(self):
        log = []
        source = Record(extrinsic=self.ext, error=lambda reason, fatal: log.append((reason, fatal)))
        altered = Extrinsics(rotation=self.ext.rotation.tolist(), translation=[0.0, 0.0, 0.0])
        Source.on_extrinsic(source, altered)
        self.assertTrue(source.blocked)
        self.assertEqual(log, [('depth_color_extrinsic_changed', True)])


class ClockCheck(unittest.TestCase):
    def test_clock_diagnostic_is_read_only(self):
        from scripts.task.jasmine_multi_point import run

        with (
            patch(
                'scripts.task.visual_servo.clock_health.preflight',
                side_effect=[ValueError('clock step'), 'no log', ''],
            ),
            patch('sys.argv', ['run.py', 'clock']),
            patch.object(run, 'RunLog', side_effect=AssertionError('created session')),
            patch.object(run, 'Runtime', side_effect=AssertionError('launched stack')),
        ):
            for reason in ('clock step', 'no log'):
                with self.assertRaisesRegex(SystemExit, reason):
                    run.main()
            run.main()
