"""D405 acquisition contract. Native depth samples, paired device exposures and calibration."""

import json
from dataclasses import dataclass
from hashlib import sha256
from types import SimpleNamespace

import numpy as np

from scripts.task.common.aruco import Camera
from scripts.tools.handeye_calibration.quality import checked_transform


@dataclass(frozen=True)
class Stamp:
    session: str
    camera_id: str
    frame_id: str
    serial: int
    exposure_s: float
    optics_sha: str


def ns(msg):
    s = msg.header.stamp
    if s.sec < 0 or not 0 <= s.nanosec < 1_000_000_000:
        raise ValueError('invalid_header_stamp')
    return int(s.sec) * 1_000_000_000 + int(s.nanosec)


def depth_image(msg):
    if (
        (msg.width, msg.height, msg.encoding) != (640, 480, '16UC1')
        or msg.is_bigendian not in (0, 1)
        or msg.step < 2 * msg.width
        or msg.step % 2
        or len(msg.data) != msg.height * msg.step
    ):
        raise ValueError('expected_native_640x480_16UC1')
    dtype = '>u2' if msg.is_bigendian else '<u2'
    return np.ndarray((msg.height, msg.width), dtype, buffer=msg.data, strides=(msg.step, 2)).astype(
        np.uint16, copy=True
    )


def stream(info, frame):
    if (
        info.header.frame_id != frame
        or (info.width, info.height) != (640, 480)
        or info.distortion_model != 'plumb_bob'
        or len(info.d) not in (4, 5)
        or info.binning_x > 1
        or info.binning_y > 1
        or info.roi.x_offset
        or info.roi.y_offset
        or info.roi.do_rectify
        or info.roi.width not in (0, 640)
        or info.roi.height not in (0, 480)
    ):
        raise ValueError('camera_info_mismatch')
    k = np.asarray(info.k, float).reshape(3, 3)
    d = np.asarray(info.d, float)
    Camera(640, 480, k, d)
    if not (0 < k[0, 2] < 640 and 0 < k[1, 2] < 480):
        raise ValueError('invalid_principal_point')
    return dict(frame=frame, k=k.tolist(), d=d.tolist(), width=640, height=480, model=info.distortion_model)


def optics_snapshot(settings, color, depth, extrinsic, serial):
    cfg = settings['limits']
    if not serial or settings['camera_serial'] and settings['camera_serial'] != serial:
        raise ValueError('camera_serial_mismatch')
    matrix = np.eye(4)
    matrix[:3, :3] = np.array(extrinsic.rotation).reshape((3, 3), order='F')
    matrix[:3, 3] = extrinsic.translation
    checked_transform(matrix)
    # region_points uses a small depth search border for the D405's nearly
    # coincident RGB and stereo depth origins. A different camera is not valid.
    if np.linalg.norm(matrix[:3, 3]) > 0.0004:
        raise ValueError('depth_color_baseline_not_supported')
    return dict(
        color=stream(color, cfg['camera_frame']),
        depth=stream(depth, cfg['depth_frame']),
        color_T_depth=matrix.tolist(),
        scale=cfg['depth_scale_m'],
        serial=serial,
        handeye_sha256=settings['handeye']['sha256'],
        tcp_offset=settings['tcp_offset'],
        work_T_color=settings['tcp_camera'],
    )


def optics_from(snapshot, settings):
    def model(k):
        d = snapshot[k]
        return Camera(d['width'], d['height'], np.array(d['k']), np.array(d['d']))

    cfg = settings['limits']
    if (
        snapshot['handeye_sha256'] != settings['handeye']['sha256']
        or snapshot['work_T_color'] != settings['tcp_camera']
        or snapshot['tcp_offset'] != settings['tcp_offset']
        or snapshot['scale'] != 0.001
        or snapshot['color']['frame'] != cfg['camera_frame']
        or snapshot['depth']['frame'] != cfg['depth_frame']
        or settings['camera_serial']
        and settings['camera_serial'] != snapshot['serial']
    ):
        raise ValueError('calibration_identity_mismatch')
    t = checked_transform(snapshot['work_T_color'])
    return SimpleNamespace(
        color=model('color'),
        depth=model('depth'),
        frame=cfg['camera_frame'],
        depth_frame=cfg['depth_frame'],
        scale=snapshot['scale'],
        color_T_depth=checked_transform(snapshot['color_T_depth']),
        work_T_color=t,
        color_T_work=np.linalg.inv(t),
        serial=snapshot['serial'],
        digest=sha256(json.dumps(snapshot, sort_keys=True, allow_nan=False).encode()).hexdigest(),
    )


class ExposurePair:
    """Use the optical frame headers for membership and hardware metadata for time."""

    def __init__(self, session, cfg, optics, *, hardware_clock=False):
        from scripts.tools.handeye_calibration.chessboard import CaptureClock

        self.clocks = [CaptureClock(), CaptureClock()]
        self.session, self.cfg, self.optics = session, cfg, optics
        self.previous = None
        self.hardware_clock = hardware_clock
        self.header_origins = None
        self.count = 0

    def read(self, pair, now_ns):
        o = self.optics
        records = []
        for (image, info, meta), frame in zip(pair, (o.frame, o.depth_frame), strict=True):
            stamp = ns(image)
            if stamp <= 0 or any(ns(m) != stamp for m in (info, meta)):
                raise ValueError('unmatched_header_stamp')
            if any(m.header.frame_id != frame for m in (image, info, meta)):
                raise ValueError('unmatched_optical_frame')
            if (image.width, image.height) != (640, 480):
                raise ValueError('unmatched_image_size')
            if now_ns < stamp and not self.hardware_clock:
                raise ValueError('unmatched_future_header')
            if now_ns - stamp > self.cfg['max_age_s'] * 1e9:
                raise ValueError('unmatched_stale_header')
            data = json.loads(meta.json_data)
            seq = data['frame_number']
            if type(seq) is not int or seq < 0 or data['clock_domain'] != 'hardware_clock':
                raise ValueError('hardware_metadata_required')
            hw = float(data['frame_timestamp']) * 0.001
            if not np.isfinite(hw) or hw <= 0:
                raise ValueError('invalid_frame_time')
            if self.hardware_clock:
                # RealSense converts device time relative to a fixed ROS origin.
                # Delivery must be fresh in the host clock, even if the synthetic
                # header gradually leads it. Never replace exposure with arrival.
                backend = int(data['backend_timestamp'])
                kernel_ns = backend * (1000 if backend >= 10**15 else 10**6)
                if kernel_ns <= 0 or kernel_ns > now_ns:
                    raise ValueError('invalid_kernel_age')
                if now_ns - kernel_ns > self.cfg['max_age_s'] * 1e9:
                    raise ValueError('stale_kernel_timestamp')
                if self.header_origins is None and abs(stamp - kernel_ns) > self.cfg['max_age_s'] * 1e9:
                    raise ValueError('invalid_header_origin')
            records.append((stamp, seq, hw, data))
        slop = self.cfg['rgbd_slop_s']
        if abs(records[0][0] - records[1][0]) > slop * 1e9 or abs(records[0][2] - records[1][2]) > slop:
            raise ValueError('rgbd_skew')
        if self.hardware_clock:
            origins = [stamp - round(hw * 1e9) for stamp, _, hw, _ in records]
            if self.header_origins is None:
                self.header_origins = origins
            if any(abs(a - b) > slop * 1e9 for a, b in zip(origins, self.header_origins)):
                raise ValueError('hardware_header_discontinuity')
        if self.previous:
            for previous, current in zip(self.previous, records):
                if any(current[i] <= previous[i] for i in range(3)):
                    raise ValueError('repeated_or_reordered_frame')
        self.previous = records
        exposure, errors = [], []
        for clock, rec in zip(self.clocks, records):
            try:
                exposure.append(clock.stamp(rec[3], now_ns))
            except (KeyError, ValueError, TypeError, OverflowError) as exc:
                errors.append(str(exc))
        if errors:
            raise ValueError(errors[0])
        if abs(exposure[0] - exposure[1]) > slop * 1e9:
            raise ValueError('rgbd_exposure_skew')
        if any(t <= 0 or t > now_ns for t in exposure):
            raise ValueError('invalid_capture_timestamp')
        if any(now_ns - t > self.cfg['max_age_s'] * 1e9 for t in exposure):
            raise ValueError('stale_capture')
        stamps = [
            Stamp(self.session, o.serial, frame, self.count, t * 1e-9, o.digest)
            for frame, t in zip((o.frame, o.depth_frame), exposure)
        ]
        self.count += 1
        raw = [
            dict(header_ns=t, frame_number=f, exposure_ns=e, metadata=meta)
            for (t, f, _, meta), e in zip(records, exposure)
        ]
        return stamps, raw


def check_pair(packet, opt, cfg, session, now, previous):
    color, depth = packet['color'], packet['depth']
    if (
        color.session != session
        or depth.session != session
        or color.camera_id != opt.serial
        or depth.camera_id != opt.serial
        or (color.frame_id, depth.frame_id) != (opt.frame, opt.depth_frame)
        or color.optics_sha != opt.digest
        or depth.optics_sha != opt.digest
        or color.serial != depth.serial
        or color.serial < 0
        or not abs(color.exposure_s - depth.exposure_s) <= cfg['rgbd_slop_s']
    ):
        raise ValueError('camera_packet_mismatch')
    for i, value in enumerate((color, depth)):
        if not 0 <= now - value.exposure_s <= cfg['max_age_s']:
            raise ValueError('stale_camera')
        if previous is not None and (
            value.serial <= previous[i].serial or value.exposure_s <= previous[i].exposure_s
        ):
            raise ValueError('exposure_order')
    return color, depth
