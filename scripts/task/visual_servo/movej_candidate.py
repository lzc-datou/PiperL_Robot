"""Checks for the explicitly selected D405 + MoveJ hardware candidate."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from scripts.tools.handeye_calibration.chessboard import camera_intrinsics


def check_profile(visual, mode, executor, rate):
    if not visual.get('movej_candidate'):
        if 'prediction' in visual:
            raise ValueError('预测器选择仅适用于实机 MoveJ 候选')
        return
    prediction = visual.get('prediction')
    fields = {'method', 'camera_hz', 'horizon_s', 'smooth_rgb', 'center_speed_mps', 'tilt_speed_deg_s'}
    if (not isinstance(prediction, dict) or set(prediction) != fields
            or prediction['method'] not in ('metric', 'frame') or prediction['camera_hz'] != 30
            or type(prediction['smooth_rgb']) is not bool
            or type(prediction['horizon_s']) not in (int, float)
            or any(type(prediction[key]) not in (int, float) or not 0. < prediction[key] <= ceiling
                   for key, ceiling in (('center_speed_mps', .30), ('tilt_speed_deg_s', 86.)))
            or not 0. < prediction['horizon_s'] <= min(.10, visual['max_age_s'])):
        raise ValueError('MoveJ 预测器要求 metric/frame、30 Hz 和不超过 100 ms 的预测时域')
    if (mode != 'real' or executor != 'movej' or rate != 200 or
            visual.get('pose_source') != 'rgb_pnp' or visual.get('tracking_response_s') != 0.
            or visual.get('joint_filter') != 'bounded' or visual.get('default_speed_scale') != .10):
        raise ValueError('MoveJ 实机候选要求显式 200 Hz MoveJ、RGB PnP、10% 初始倍率和零额外响应前瞻')


def check_lens(info, expected):
    k, d = camera_intrinsics(info)
    if (info.width != expected.width or info.height != expected.height or
            info.distortion_model != expected.distortion_model or
            not np.allclose(k.ravel(), expected.k, rtol=0., atol=1e-5) or
            not np.allclose(d, expected.d, rtol=0., atol=1e-7)):
        raise ValueError('D405 彩色分辨率或内参与手眼会话不匹配')


def reference_lens(directory):
    samples = json.loads((Path(directory)/'samples.json').read_text())
    if not isinstance(samples, list) or not samples:
        raise ValueError('手眼会话缺少相机样本')
    expected = None
    for sample in samples:
        try:
            info = SimpleNamespace(**sample['camera_info'])
            if expected is None:
                expected = info
            check_lens(info, expected)
        except (KeyError, AttributeError, TypeError, ValueError) as exc:
            raise ValueError('手眼样本缺少有效且一致的彩色内参') from exc
    return expected
