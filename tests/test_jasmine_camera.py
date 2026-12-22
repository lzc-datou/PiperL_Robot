"""Camera and simulation checks for static multi-point visits. No physical devices."""

import json
import os
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Record
from unittest.mock import patch

import numpy as np

from scripts.task.jasmine_multi_point.camera.configuration import PROFILE, prepare, real_settings, transport
from scripts.task.jasmine_multi_point.camera.rgbd import (
    Stamp,
    check_pair,
    depth_image,
    ns,
    optics_from,
    optics_snapshot,
    stream,
)
from scripts.task.jasmine_multi_point.paths import ASSETS, ROOT
from scripts.task.jasmine_multi_point.simulation.camera import Optics
from scripts.task.jasmine_multi_point.simulation.render import Mesh, Renderer
from scripts.task.visual_servo.geometry import tcp_transform

HAND_EYE = '20261214_182620_929847'
OPTICS = Optics()


def camera_info(camera, frame):
    return Record(
        header=Record(frame_id=frame),
        width=640,
        height=480,
        binning_x=0,
        binning_y=0,
        distortion_model='plumb_bob',
        roi=Record(x_offset=0, y_offset=0, width=0, height=0, do_rectify=False),
        k=camera.matrix.ravel(),
        d=camera.distortion,
    )


def optics_packet():
    config = prepare('sim')
    o = Optics()
    t = o.color_T_depth
    ext = Record(rotation=t[:3, :3].ravel(order='F'), translation=t[:3, 3])
    snapshot = optics_snapshot(
        config, camera_info(o.color, o.frame), camera_info(o.depth, o.depth_frame), ext, 'fixture'
    )

    return config, snapshot


def packet(o, t=10.0):
    color = Stamp('test', 'fixture', o.frame, 7, t, o.digest)
    return dict(color=color, depth=replace(color, frame_id=o.depth_frame))


class CalibrationTests(unittest.TestCase):
    def test_mount_and_handeye(self):
        c = prepare('observe', handeye_dir=HAND_EYE)
        self.assertEqual(c['work_tcp']['kind'], 'nominal_cad')
        np.testing.assert_allclose(c['tcp_offset'], [0.0, -0.06, 0.082, 0.0, 0.0, 0.0], atol=1e-10)
        t = np.array(json.loads((Path(c['handeye']['directory']) / 'T_end_camera.json').read_bytes()))
        np.testing.assert_allclose(
            tcp_transform(c['tcp_offset']) @ c['tcp_camera'],
            tcp_transform(c['handeye']['calibration_tcp_offset']) @ t,
            atol=1e-12,
        )
        self.assertEqual(c['limits']['camera_topic'], '/handeye/handeye_d405')

    def test_control_does_not_take_observe_defaults(self):
        args = dict(
            handeye_dir=HAND_EYE,
            serial='123456789',
            verified_cad=True,
            site_checked=True,
        )
        for missing in args:
            with self.subTest(missing=missing), self.assertRaises(ValueError):
                prepare('real', **{k: v for k, v in args.items() if k != missing})

        with self.assertRaises(ValueError):
            prepare('real', **dict(args, serial='fixture'))
        with self.assertRaises(ValueError):
            prepare('sim', **args)

    def test_tcp_archive_mismatch_rejected(self):
        # Use a separate TCP example, not an unverified current installation.
        path = ROOT / 'scripts/tools/tcp_calibration/results/cam_connector_002'
        files = list(path.glob('20261204_112604_757246_b61085/profile.yaml'))
        if not files:
            self.skipTest('old tool archive unavailable')
        old = prepare('observe', handeye_dir=HAND_EYE, tcp_file=files[0])
        self.assertGreater(np.linalg.norm(old['work_tcp']['delta_m'][:2]), 0.006)
        with self.assertRaisesRegex(ValueError, 'TCP'):
            prepare(
                'real',
                handeye_dir=HAND_EYE,
                serial='123456789',
                tcp_file=files[0],
                site_checked=True,
            )

    def test_recheck_device_and_calibration(self):
        initial = prepare('observe', handeye_dir=HAND_EYE)
        verified = real_settings(initial, '123456789', None)
        self.assertEqual(verified['tcp_camera'], initial['tcp_camera'])
        self.assertEqual(verified['camera_serial'], '123456789')
        for changed in (
            dict(initial, camera_serial='888999000'),
            dict(initial, scene={}),
            dict(initial, limits={}),
        ):
            with self.assertRaisesRegex(ValueError, '已变化'):
                real_settings(changed, '123456789', None)

    def test_recheck_rejects_changed_custom_table_and_incompatible_control(self):
        import yaml

        from scripts.task.jasmine_multi_point import paths

        with TemporaryDirectory() as directory:
            path = Path(directory) / 'scene.yaml'
            table = yaml.safe_load((paths.CONFIG / 'scene.yaml').read_text())
            table['objects'][0]['position_m'][2] -= 0.01
            path.write_text(yaml.safe_dump(table))
            original = prepare('observe', handeye_dir=HAND_EYE, scene_path=path)
            self.assertEqual(real_settings(original, '123456789', None, path)['scene'], original['scene'])
            table['objects'][0]['position_m'][2] += 0.01
            path.write_text(yaml.safe_dump(table))
            with self.assertRaisesRegex(ValueError, '场景已变化'):
                real_settings(original, '123456789', None, path)
        with patch(
            'scripts.task.jasmine_multi_point.camera.configuration.load_config',
            return_value={'control': {'joint_command_mode': 'mit_tracking'}},
        ):
            with self.assertRaisesRegex(ValueError, '官方位置执行链'):
                real_settings(original, '123456789', None)

    def test_isolated_transport(self):
        env = dict(
            ROS_DOMAIN_ID='96',
            RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
            ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
            FASTRTPS_DEFAULT_PROFILES_FILE=str(PROFILE),
        )
        with patch.dict(os.environ, env, clear=True):
            transport('sim')
            with self.assertRaises(ValueError):
                transport('real')
            with self.assertRaises(ValueError):
                transport('observe')
            for k, v in [
                ('ROS_DOMAIN_ID', '64'),
                ('RMW_IMPLEMENTATION', 'bad'),
                ('ROS_STATIC_PEERS', 'localhost'),
                ('FASTRTPS_DEFAULT_PROFILES_FILE', 'other'),
            ]:
                with patch.dict(os.environ, {k: v}), self.assertRaises(ValueError):
                    transport('sim')


class ImageTests(unittest.TestCase):
    def setUp(self):
        self.cfg, self.spec = optics_packet()
        self.optics = optics_from(self.spec, self.cfg)
        self.limits = self.cfg['limits']

    def test_raw_depth_endian_and_padding(self):
        values = np.zeros((480, 644), np.uint16)
        values[1, 2], values[0, 0], values[-1, -1] = 251, 320, 65000
        for big in [0, 1]:
            msg = Record(
                width=640,
                height=480,
                encoding='16UC1',
                step=1288,
                is_bigendian=big,
                data=values.astype('>u2' if big else '<u2').tobytes(),
            )
            actual = depth_image(msg)
            np.testing.assert_array_equal(actual, values[:, :640])
            self.assertAlmostEqual(actual[1, 2] * self.optics.scale, 0.251)

    def test_depth_not_guessed(self):
        msg = dict(width=640, height=480, encoding='16UC1', step=1280, is_bigendian=0, data=bytes(1280 * 480))
        for k, v in [
            ('encoding', '32FC1'),
            ('data', bytes(99)),
            ('width', 320),
            ('step', 1279),
            ('is_bigendian', 3),
        ]:
            with self.subTest(field=k), self.assertRaises(ValueError):
                depth_image(Record(**dict(msg, **{k: v})))
        with self.assertRaises(ValueError):
            ns(Record(header=Record(stamp=Record(sec=0, nanosec=10**9))))

    def test_extrinsic_column_major(self):
        t = self.optics.color_T_depth
        np.testing.assert_allclose(t, Optics().color_T_depth, atol=1e-12)
        self.assertGreater(t[0, 1], 0)
        self.assertFalse(np.allclose(self.optics.color.matrix, self.optics.depth.matrix))
        self.assertEqual(len(self.optics.digest), 64)

    def test_optics_mismatch(self):
        for k, v in [
            ('serial', 'other'),
            ('handeye_sha256', 'old'),
            ('scale', 0.0001),
            ('tcp_offset', [0.0] * 6),
            ('work_T_color', np.eye(4).tolist()),
        ]:
            with self.subTest(k=k), self.assertRaises(ValueError):
                optics_from(dict(self.spec, **{k: v}), self.cfg)
        a = self.optics
        c, d = camera_info(a.color, a.frame), camera_info(a.depth, a.depth_frame)
        with self.assertRaises(ValueError):
            optics_snapshot(self.cfg, c, d, Record(rotation=np.eye(3), translation=[0.05, 0, 0]), a.serial)
        c.roi.x_offset = 1
        with self.assertRaises(ValueError):
            stream(c, a.frame)
        with self.assertRaises(ValueError):
            stream(d, a.frame)

    def test_pair_identity(self):
        p = packet(self.optics)

        def check(p, previous=None, now=10.1):
            return check_pair(p, self.optics, self.limits, 'test', now, previous)

        stamps = check(p)
        with self.assertRaises(ValueError):
            check(p, stamps)
        for t in (9.999, 10.231):
            with self.assertRaises(ValueError):
                check(p, now=t)
        for k, v in [
            ('session', 'old'),
            ('serial', 8),
            ('exposure_s', 9.97),
            ('frame_id', self.optics.frame),
            ('camera_id', 'other'),
            ('optics_sha', 'other'),
        ]:
            with self.subTest(k=k), self.assertRaises(ValueError):
                check(dict(p, depth=replace(p['depth'], **{k: v})))


class TimingAndIdentity(unittest.TestCase):
    def test_raster_cache_preserves_new_exposures_and_tracks_every_pose(self):
        r = Renderer.__new__(Renderer)
        r.seed, r.optics, r.previous = 7, OPTICS, None
        color = np.zeros((480, 640, 3), np.uint8)
        native = np.full((480, 640), 0.188, np.float32)
        tool, bud = np.eye(4), np.eye(4)
        scene = [(bud, object())]
        with patch.object(r, 'rasterize', return_value=(color, native)) as draw:
            _, first = r.capture(tool, scene, 1)
            _, second = r.capture(tool, scene, 2)
            self.assertFalse(np.array_equal(first, second))
            self.assertEqual(draw.call_count, 1)
            tool[0, 3] += 1.0e-9
            _, same_seed = r.capture(tool, scene, 2)
            np.testing.assert_array_equal(second, same_seed)
            bud[1, 3] += 1.0e-9
            r.capture(tool, scene, 3)
            r.capture(tool, [(bud, object())], 4)
            self.assertEqual(draw.call_count, 4)

    def test_right_edge_raster_writes_only_covered_lanes_and_keeps_nearest_depth(self):
        if not all((ASSETS / name).is_file() for name in ('raster.so', 'meshes.npz')):
            self.skipTest('先生成仿真网格和光栅器')
        r = Renderer(OPTICS)
        self.addCleanup(r.pool.shutdown)
        # A 19 pixel span overlaps the final three lanes at the end of the last row.
        r.k[0] = np.array([500.0, 500.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0, 0.0], np.float32)
        uv = np.array([[621.0, 472.0], [641.0, 472.0], [641.0, 482.0], [621.0, 482.0]])
        xyz = np.c_[(uv - [320.0, 240.0]) * 0.0005, np.full(4, 0.25)]
        faces = np.array([[0, 1, 2], [0, 2, 3]])
        front = Mesh(xyz, faces, [40.0, 110.0, 220.0])
        back = Mesh(1.5 * xyz, faces, [200.0, 110.0, 20.0])
        storage = np.zeros((480 * 640 + 16, 4), np.uint8)
        depth = np.ones(480 * 640 + 16, np.float32)
        z = depth[:-16].reshape(480, 640)
        out = storage[:-16].reshape(480, 640, 4)
        r.draw(np.eye(4), front, 0, z, out)
        original = out.copy()
        self.assertTrue(np.all(z[473:, 622:] < 0.251))
        self.assertTrue(np.all(out[473:, 622:, 2] > out[473:, 622:, 0]))
        r.draw(np.eye(4), back, 0, z, out)
        np.testing.assert_array_equal(original[473:, 622:], out[473:, 622:])
        self.assertFalse(np.any(out[:, :620]))
        self.assertFalse(np.any(storage[-16:]))
        self.assertTrue(np.all(depth[-16:] == 1.0))


class InferenceTransport(unittest.TestCase):
    def test_private_slot_preserves_identical_pixels_and_history(self):
        import zlib

        from scripts.task.jasmine_multi_point.perception.inference import (
            FRAME,
            read_frame,
            session_frame,
            writable_slot,
        )

        image = np.arange(np.prod(FRAME), dtype=np.uint8).reshape(FRAME)
        with TemporaryDirectory() as folder:
            directory = Path(folder)
            with session_frame(directory) as (name, reader), writable_slot(directory, name) as writer:
                writer[:] = memoryview(image).cast('B')
                previous = read_frame(reader, zlib.crc32(image))
                writer[0] = 255
                with self.assertRaisesRegex(ValueError, '校验失败'):
                    read_frame(reader, zlib.crc32(image))
                np.testing.assert_array_equal(previous, image)
                with self.assertRaises(ValueError):
                    writable_slot(directory, '../' + name)
            self.assertFalse((directory / name).exists())

    def test_invalid_slot_size_and_symlink_are_refused(self):
        from scripts.task.jasmine_multi_point.perception.inference import writable_slot

        with TemporaryDirectory() as folder:
            directory = Path(folder)
            short = directory / 'bgr_short.slot'
            short.write_bytes(b'bad')
            with self.assertRaises(ValueError):
                writable_slot(directory, short.name)
            link = directory / 'bgr_link.slot'
            link.symlink_to(short)
            with self.assertRaises(OSError):
                writable_slot(directory, link.name)

    def test_initial_handshake_only_retries_when_no_fifo_reader(self):
        import errno

        from scripts.task.jasmine_multi_point.perception.inference import Channel

        channel = Record(rx='rx', tx='tx', timeout=1.0)
        with patch('os.open', side_effect=[7, OSError(errno.ENXIO, 'not ready'), 8]):
            Channel.connect(channel)
        self.assertEqual((channel.reader, channel.writer), (7, 8))
        with patch('os.open', side_effect=[9, PermissionError(errno.EACCES, 'denied')]):
            with self.assertRaises(PermissionError):
                Channel.connect(channel)
