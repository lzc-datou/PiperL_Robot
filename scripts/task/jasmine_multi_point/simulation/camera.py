"""Calibrated RGB-D projection, exposure identity, and work-TCP consistency."""

import hashlib

import numpy as np
import yaml

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.common.aruco import Camera
from scripts.task.visual_servo.geometry import calibration, tcp_transform

from ..paths import CONFIG, ROOT

CAMERA_ID = 'sim-D405-wrist'


class Optics:
    def __init__(self):
        raw = (CONFIG / 'camera.yaml').read_bytes()
        self.digest = hashlib.sha256(raw).hexdigest()
        data = yaml.safe_load(raw)
        self.frame = data['streams']['color']['frame_id']
        self.depth_frame = data['streams']['depth']['frame_id']
        self.scale = float(data['scale_m_per_unit'])
        self.color_T_depth = np.asarray(data['color_T_depth'])
        self.work_T_color = np.linalg.solve(tcp_transform(d405_front_tcp()), np.asarray(data['end_T_camera']))
        # The archived extrinsic used the zero-offset TCP. Cross-check if the source exists.
        session = ROOT / 'scripts/tools/handeye_calibration/results' / data['session']
        if session.is_dir():
            t, _, info = calibration(dict(frame=self.frame), session, work_offset=d405_front_tcp())
            if info['sha256'] != data['matrix_sha256'] or not np.allclose(t, self.work_T_color, atol=1e-9):
                raise ValueError('归档手眼、工作 TCP 与仿真快照不符')
        for name in ('depth', 'color'):
            s = data['streams'][name]
            if s['distortion_model'] != 'plumb_bob' or (s['width'], s['height']) != (640, 480):
                raise ValueError('仿真流格式不匹配')
            setattr(self, name, Camera(s['width'], s['height'], np.array(s['k']), np.array(s['d'])))
        self.color_T_work = np.linalg.inv(self.work_T_color)
