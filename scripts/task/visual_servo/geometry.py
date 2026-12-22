"""Eye-in-hand target geometry. Distances in metres, rotations in base_link."""
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
import hashlib
import json

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .square_motion import SquareMotion, square_axis
from scripts.task.common.servo.geometry import (
    matrix, pose7, joint_boundary,
)
from scripts.task.common.servo.motion import MetricMotion
from scripts.tools.handeye_calibration.paths import result_directory
from scripts.tools.handeye_calibration.quality import checked_transform

DEFAULT = Path(__file__).with_name('config') / 'config.yaml'
POSE_TOPIC = '/piper_servo/vision/depth_chessboard/pose'
SIM_TOPIC = '/piper_servo/sim/chessboard/pose'
SIM_FRAME = 'sim_camera_color_optical_frame'


def nearby_poses(target, actual, distance, position_tol, orientation_tol, *, boundary=None, fixed_rotation=False):
    """Candidate poses along the approach, shortened at a geometric boundary."""
    current_rotation = Rotation.from_quat(actual[3:])
    goal_rotation = Rotation.from_quat(target[3:])
    if fixed_rotation:
        current_rotation = goal_rotation
    displacement = target[:3]-actual[:3]
    correction = (goal_rotation*current_rotation.inv()).as_rotvec()
    angle = np.linalg.norm(correction)

    def step(direction, turn, fraction):
        def pose_at(amount):
            rotation = Rotation.from_rotvec(turn*amount)*current_rotation
            return np.r_[actual[:3]+direction*amount, rotation.as_quat()]

        if boundary is not None and boundary(pose_at(fraction)):
            if boundary(actual):
                return None  # No interior point on this portion of the approach.
            low, high = 0., fraction
            for _ in range(12):
                mid = (low+high)/2.
                if boundary(pose_at(mid)):
                    high = mid
                else:
                    low = mid
            fraction = low
        if (np.linalg.norm(direction)*fraction <= position_tol and
                np.linalg.norm(turn)*fraction <= orientation_tol):
            return None
        return pose_at(fraction)

    fraction = min(.5, .025/max(np.linalg.norm(displacement), 1e-12), np.deg2rad(4.)/max(angle, 1e-12))
    mixed = step(displacement, correction, fraction)
    if mixed is not None:
        yield ('分段纠倾' if angle*fraction > orientation_tol else '分段接近'), mixed
    if angle > orientation_tol:
        # Preserve the desired standoff with the camera's current tool attitude.
        direction = np.array([0., 0., 1.])
        approach = displacement + distance*(goal_rotation.apply(direction)-current_rotation.apply(direction))
        length = np.linalg.norm(approach)
        translation = step(approach, np.zeros(3), min(.5, .015/max(length, 1e-12)))
        if translation is not None:
            yield '先平移', translation
    if boundary is not None and mixed is not None:
        previous = mixed
        # Near a singular posture, even a short Cartesian displacement can
        # require a large joint change. Offer smaller checks down to the deadband.
        for ratio in (.4, .16, .064):
            shorter = step(displacement, correction, ratio*fraction)
            if shorter is None:
                break
            if not np.allclose(shorter, previous, atol=1e-6, rtol=0.):
                yield '缩短接近步长', shorter
                previous = shorter


def uses_joint_qp(cfg):
    """One control path, independent of how RGB-D observations arrive."""
    return cfg.get('joint_solver') == 'unified' or cfg.get('sim_servo') == 'unified'


def validate_control_mode(cfg, mode, predictive):
    if 'sim_motion_preview' in cfg and (mode != 'sim' or not cfg.get('sim_movej_axis_limits')
            or cfg.get('tracking_executor') != 'movej' or type(cfg['sim_motion_preview']) is not bool):
        raise ValueError('运动预测实验仅适用于逐轴限速的 MoveJ 纯仿真')
    if 'sim_movej_axis_limits' in cfg and (mode != 'sim' or not cfg.get('sim_movej_preview')
            or type(cfg['sim_movej_axis_limits']) is not bool):
        raise ValueError('逐轴限速对照仅适用于 MoveJ 快速仿真')
    if 'sim_movej_preview' in cfg and (mode != 'sim' or not uses_joint_qp(cfg)
            or cfg.get('pose_source') not in ('rgb_pnp', 'sim_current')
            or type(cfg['sim_movej_preview']) is not bool):
        raise ValueError('快速运动估计仅用于仿真单码联合 QP')
    if 'sim_pnp_hd' in cfg and (mode != 'sim' or cfg.get('pose_source') != 'rgb_pnp'
                                or type(cfg['sim_pnp_hd']) is not bool):
        raise ValueError('高清模拟镜头仅用于彩色 PnP 图像仿真')
    if 'sim_target_rate' in cfg and mode != 'sim':
        raise ValueError('模拟目标运动倍率只允许纯仿真')
    if 'sim_rgb_noise' in cfg and mode != 'sim':
        raise ValueError('彩色相机噪声仅用于仿真')
    if cfg.get('pose_source') == 'sim_current' and (mode != 'sim' or not predictive or 'sim_replay' not in cfg):
        raise ValueError('当前位姿对照仅用于实机特性纯仿真')
    if cfg.get('pose_source') == 'rgb_pnp':
        if mode == 'sim' and 'sim_replay' not in cfg:
            raise ValueError('PnP 仿真请使用独立的 30 Hz 彩色回放配置')
        if (mode == 'observe' and 'joint_solver' in cfg and not predictive and
                not any(k.startswith('sim_') for k in cfg)):
            return
        if mode not in ('real', 'sim') or not predictive or not uses_joint_qp(cfg):
            raise ValueError('单码 PnP 只支持只读预览或统一 QP 预测跟踪')
    if 'sim_prediction_gain' in cfg and (mode != 'sim' or 'sim_replay' not in cfg):
        raise ValueError('预测增益对照仅用于实机特性仿真')
    if 'joint_filter' in cfg and (cfg['joint_filter'] not in ('boxcar', 'bounded') or not uses_joint_qp(cfg)):
        raise ValueError('关节滤波器仅支持统一 QP 的 boxcar 或 bounded')
    if (cfg.get('square_motion') or 'sim_replay' in cfg or 'sim_scenario' in cfg or cfg.get('depth_trend')) and mode != 'sim':
        raise ValueError('sim_replay 仅允许纯仿真')
    if cfg.get('joint_solver') == 'unified':
        if mode not in ('sim', 'real') or not predictive:
            raise ValueError('统一关节 QP 需要 sim 或 real 连续预测跟踪和 --velocity-servo --predictive')
    elif (cfg.get('sim_servo') or cfg.get('dynamic_view')) and (mode != 'sim' or not predictive):
        raise ValueError('实验配置只允许 --mode sim --velocity-servo --predictive')
    if mode == 'real' and (cfg.get('sim_servo') or cfg.get('sim_local_rgbd') or
                           cfg.get('sim_start_after_ready') or cfg.get('sim_camera_hz') or
                           (uses_joint_qp(cfg) and cfg.get('sim_dynamic_board'))):
        raise ValueError('实机禁止使用仿真输入配置')


def settings(path=DEFAULT):
    path = Path(path).resolve()
    cfg = yaml.safe_load(path.read_text())
    if cfg.pop('qp_common', False):
        common = yaml.safe_load(Path(__file__).with_name('config').joinpath('control_common.yaml').read_text())
        cfg = {**common, **cfg}
    if 'sim_scenario' in cfg:
        from .sim_trajectory import scenario_name
        scenario_name(cfg)
    if 'sim_target_speed_mm_s' in cfg:
        from .sim_trajectory import combined_rate, load, scenario_name
        if ('sim_target_rate' in cfg or not cfg.get('sim_dynamic_board') or 'sim_replay' not in cfg
                or scenario_name(cfg) not in ('combined', 'sweep')):
            raise ValueError('板中心峰速仅用于 combined 或 sweep 动态回放，不能同时指定时间倍率')
        cfg['sim_target_rate'] = combined_rate(cfg['sim_target_speed_mm_s'], load()['profiles'][scenario_name(cfg)])
    elif 'sim_target_rate' in cfg:
        rate = cfg['sim_target_rate']
        if ('sim_replay' not in cfg or not cfg.get('sim_dynamic_board')
                or type(rate) not in (float, int) or not .1 <= rate <= 1.):
            raise ValueError('模拟目标运动倍率需要动态回放且取值在 0.1 到 1 之间')
    if 'sim_replay' in cfg:
        from .sim_replay import validate
        validate(cfg['sim_replay'])
        if (cfg.get('sim_servo') != 'unified' or
                bool(cfg.get('sim_local_rgbd')) == (cfg.get('pose_source') == 'sim_current')
                or cfg.get('sim_camera_hz') != 30):
            raise ValueError('sim_replay 需要 30 Hz 进程内图像或当前位姿对照、统一 QP 和模型 TCP')
    if cfg.setdefault('tracking_mode', 'normal_align') not in ('normal_align', 'center_only'):
        raise ValueError('tracking_mode 须为 center_only 或 normal_align')
    for flag in ('square_motion', 'depth_trend', 'sim_local_rgbd', 'sim_dynamic_board', 'sim_start_after_ready', 'dynamic_view', 'periodic_fit', 'motion_normal_fit', 'limit_pursuit', 'adaptive_timing',
                 'roll_relief', 'workpoint_feedforward', 'aruco_refine_normal', 'center_alpha_beta', 'pnp_roi'):
        if type(cfg.get(flag, False)) is not bool:
            raise ValueError(f'{flag} 必须为布尔值')
    if 'sim_correlated_center' in cfg and (not cfg.get('square_motion') or type(cfg['sim_correlated_center']) is not bool):
        raise ValueError('sim_correlated_center 仅允许方形角点仿真')
    if cfg.get('square_motion') and not (cfg.get('depth_trend') and cfg.get('sim_servo') == 'unified' and cfg.get('sim_local_rgbd')):
        raise ValueError('square_motion 仅用于带深度趋势估计的本地图像仿真')
    if 'sim_camera_hz' in cfg and ((not cfg.get('sim_local_rgbd') and cfg.get('pose_source') != 'sim_current')
                                   or type(cfg['sim_camera_hz']) is not int
                                   or cfg['sim_camera_hz'] not in (25, 30)):
        raise ValueError('sim_camera_hz 仅支持进程内模拟图像的 25 或 30 Hz')
    if cfg.get('sim_local_rgbd') and cfg.get('sim_servo') != 'unified':
        raise ValueError('进程内图像检测只支持统一关节求解的纯仿真')
    if 'sim_prediction_gain' in cfg:
        gain = cfg['sim_prediction_gain']
        if type(gain) not in (int, float) or not 0 < gain <= 16 or cfg.get('sim_servo') != 'unified':
            raise ValueError('sim_prediction_gain 需要统一 QP，取值 (0, 16]')
    if 'metric_prediction_gain' in cfg:
        gain = cfg['metric_prediction_gain']
        if (cfg.get('pose_source') not in ('rgb_pnp', 'sim_current')
                or type(gain) not in (int, float) or not 0 < gain <= 16):
            raise ValueError('metric_prediction_gain 仅用于单码位姿，取值 (0, 16]')
    if 'tracking_response_s' in cfg:
        delay = cfg['tracking_response_s']
        zero_lead = cfg.get('movej_candidate') is True and delay == 0.
        if ((cfg.get('joint_solver') != 'unified' and 'sim_replay' not in cfg)
                or type(delay) not in (int, float) or not (zero_lead or 0. < delay <= .1)):
            raise ValueError('tracking_response_s 需要统一关节 QP 且范围为 (0, 0.1] 秒')
    if 'joint_solver' in cfg:
        if cfg['joint_solver'] != 'unified' or 'sim_servo' in cfg or 'sim_normal_gain' in cfg:
            raise ValueError('joint_solver 仅支持 unified，不能混用仿真求解器选项')
        if not cfg.get('roll_relief') or not cfg.get('dynamic_view'):
            raise ValueError('统一关节 QP 配置需启用零空间避让及动态视野')
    if uses_joint_qp(cfg):
        key = 'normal_gain' if 'joint_solver' in cfg else 'sim_normal_gain'
        gain = cfg.setdefault(key, 2.5)
        if isinstance(gain, bool) or not isinstance(gain, (int, float)) or not 0. < gain <= 8.:
            raise ValueError(f'{key} 必须大于 0 且不超过 8')
    if cfg.get('sim_servo') not in (None, 'simplified', 'unified'):
        raise ValueError('未知仿真控制选项')
    if (cfg.get('sim_servo') or uses_joint_qp(cfg)) and (cfg['tracking_mode'] != 'normal_align' or
                                not cfg.get('center_alpha_beta') or cfg.get('workpoint_feedforward')):
        raise ValueError('实验控制需要法向跟踪和连续工作点')
    if cfg.get('workpoint_feedforward') and cfg['tracking_mode'] != 'normal_align':
        raise ValueError('工作点前馈要求 normal_align')
    if cfg.get('aruco_refine_normal'):
        raise ValueError('纯深度任务要求 aruco_refine_normal 为 false')
    reserve = cfg.setdefault('j4_brake_reserve_deg', 2.)
    if isinstance(reserve, bool) or not isinstance(reserve, (int, float)) or not np.isfinite(reserve) or reserve < 0.:
        raise ValueError('j4_brake_reserve_deg 必须是非负有限数')
    age_cap = cfg.setdefault('max_age_compensation_s', 0.)
    if isinstance(age_cap, bool) or not isinstance(age_cap, (float,int)) or not 0 <= age_cap <= .15:
        raise ValueError('max_age_compensation_s 必须在 0–0.15 秒范围内')
    lead = cfg.get('motion_lead_s', 0.)
    if isinstance(lead, bool) or not isinstance(lead, (int, float)) or not 0 <= lead <= .30:
        raise ValueError('motion_lead_s 必须在 0–0.30 秒范围内')
    delay = cfg.setdefault('linear_braking_delay_s', 0.)
    if not np.isfinite(delay) or delay < 0.:
        raise ValueError('linear_braking_delay_s 必须是非负有限数')
    cfg.setdefault('tracking_loss_timeout_s', 1.5)  # Existing task configurations.
    cfg.setdefault('brake_window_s', min(.10, cfg['tracking_loss_timeout_s']-cfg['max_age_s']))
    for key, value in dict(default_speed_scale=.5, stationary_position_m=.001, stationary_angle_deg=.35,
                           frozen_progress_window_s=1.5, feedforward_filter_s=.06,
                           feedforward_gain=.85, feedforward_max_mps=.12, feedforward_deadband_mps=.006,
                           feedforward_position_band_m=.010,
                           view_margin_px=14., view_prediction_s=.20,
                           normal_goal_rate_deg_s=18., normal_filter_s=.20, center_filter_s=.05, linear_acceleration_mps2=.20, angular_acceleration_deg_s2=40.).items():
        cfg.setdefault(key, value)
    for key in ('distance_m', 'linear_speed_mps', 'angular_speed_deg_s',
                'max_age_s', 'max_feedback_gap_s',
                'stationary_position_m', 'stationary_angle_deg', 'normal_filter_s', 'normal_goal_rate_deg_s', 'center_filter_s', 'frozen_progress_window_s',
                'feedforward_filter_s', 'feedforward_max_mps', 'feedforward_deadband_mps', 'feedforward_position_band_m',
                'view_margin_px', 'view_prediction_s',
                'linear_acceleration_mps2', 'angular_acceleration_deg_s2'):
        if not np.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} 必须是正有限数')
    mit_gain = cfg.get('mit_feedforward_gain', cfg['feedforward_gain'])
    if isinstance(mit_gain, bool) or not isinstance(mit_gain, (int, float)) or not 0. <= mit_gain <= 1.:
        raise ValueError('mit_feedforward_gain 必须在 0 至 1')
    if not 0. <= cfg['feedforward_gain'] <= 1. or cfg['feedforward_deadband_mps'] >= cfg['feedforward_max_mps']:
        raise ValueError('视觉前馈增益须在 0 至 1，死区须小于速度上限')
    if not 0 < cfg['brake_window_s'] <= min(.15, cfg['tracking_loss_timeout_s']-cfg['max_age_s']):
        raise ValueError('短时迟帧减速窗口应在失联超时以内且最多 0.15 秒')
    if not .1 <= cfg['default_speed_scale'] <= 1.:
        raise ValueError('默认速度比例须在面板范围 10% 至 100% 内')
    if not (cfg['max_feedback_gap_s'] <= cfg['max_age_s'] <= 1):
        raise ValueError('反馈间隔与观测时效配置无效')
    if not (np.isfinite(cfg['tracking_loss_timeout_s']) and
            cfg['tracking_loss_timeout_s'] > cfg['max_age_s']):
        raise ValueError('跟踪失联超时应为大于单帧运动有效期的有限数')
    if type(cfg['retreat_frames']) is not int or cfg['retreat_frames'] < 1:
        raise ValueError('退回确认帧数必须为正整数')
    if cfg['workspace_min_m'] is not None or cfg['workspace_max_m'] is not None:
        limits = np.array([cfg['workspace_min_m'], cfg['workspace_max_m']], dtype=float)
        if limits.shape != (2, 3) or not np.isfinite(limits).all() or np.any(limits[0] >= limits[1]):
            raise ValueError('工作空间上下界无效')
    for key in ('board_config', 'servo_config'):
        cfg[key] = str((path.parent / cfg[key]).resolve())
    if cfg.get('tcp_file'):
        cfg['tcp_file'] = str((path.parent / Path(cfg['tcp_file']).expanduser()).resolve())
    board = yaml.safe_load(Path(cfg['board_config']).read_text())
    from scripts.tools.handeye_calibration.chessboard import board_settings
    if not isinstance(board, dict) or board.get('target') not in ('chessboard', 'aruco'):
        raise ValueError('board_config.target 须为 chessboard 或 aruco')
    # Older task files kept ArUco options inline and pointed to a hand-eye profile.
    legacy = 'aruco' in cfg and 'aruco' not in board
    if 'aruco' in cfg and 'aruco' in board:
        raise ValueError('请只在 board_config 中设置 aruco')
    cfg['target'] = 'chessboard' if legacy else board['target']
    cfg['aruco'] = cfg.get('aruco', board.get('aruco', {}))
    if not isinstance(cfg['aruco'], dict):
        raise ValueError('aruco 须为配置映射')
    if cfg['target'] == 'aruco' and not cfg['aruco'].get('dictionary'):
        raise ValueError('请填写 board_config 中的 aruco.dictionary')
    if cfg.get('pose_source', 'depth') not in ('depth', 'rgb_pnp', 'sim_current'):
        raise ValueError('未知 pose_source')
    if 'sim_rgb_noise' in cfg and ('sim_replay' not in cfg or cfg.get('pose_source') != 'rgb_pnp'
                                   or cfg['sim_rgb_noise'] not in ('pnp_static', 'legacy_center')):
        raise ValueError('sim_rgb_noise 只允许 PnP 图像仿真的 pnp_static 或 legacy_center')
    if cfg.get('pose_source') == 'rgb_pnp' and 'sim_replay' in cfg and any(
            cfg['sim_replay'][k] for k in ('rgb_depth_skew_ms', 'depth_step_mm', 'depth_holes')):
        raise ValueError('纯 RGB 仿真不使用深度扰动')
    if cfg.get('pose_source') in ('rgb_pnp', 'sim_current'):
        options = cfg['aruco']
        if (cfg['target'] != 'aruco' or options.get('marker_size_m') != .060
                or options.get('marker_sizes_m', {}) != {} or options.get('dictionary') != 'DICT_ARUCO_ORIGINAL'):
            raise ValueError('PnP 需要 DICT_ARUCO_ORIGINAL 单码，黑框外边长 60 mm，无单独 ID 覆盖')
        if not uses_joint_qp(cfg) or not cfg.get('roll_relief') or not cfg.get('dynamic_view'):
            raise ValueError('PnP 要求统一 QP、滚转优化和视野保护')
        if cfg.get('square_motion') or cfg.get('depth_trend') or cfg.get('aruco_refine_normal'):
            raise ValueError('纯 RGB PnP 不能与深度估计或仿真角点估计混用')
        if cfg['pose_source'] == 'sim_current':
            if ('sim_replay' not in cfg or 'pnp_solver' in cfg or
                    any(value for key, value in cfg['sim_replay'].items() if key not in ('joint_extra_ms', 'seed'))):
                raise ValueError('当前位姿对照仅保留执行延迟，禁止图像扰动或 PnP')
        elif cfg.setdefault('pnp_solver', 'ippe_lm') != 'ippe_lm':
            raise ValueError('在线 PnP 需要 ippe_lm 双解检查')
        error = options.get('max_reprojection_px', 1.)
        if type(error) not in (int, float) or not 0 < error <= 1.:
            raise ValueError('max_reprojection_px 需要在 (0, 1] px')
    elif 'pnp_solver' in cfg:
        raise ValueError('pnp_solver 仅适用于 rgb_pnp')
    name = cfg.get('camera_name', board.get('camera_name', 'handeye_d405'))
    namespace = cfg.get('camera_namespace', board.get('camera_namespace', 'handeye'))
    pattern, size = board_settings(board.get('chessboard'))
    cfg.update(pattern=pattern, size=size, frame=name+'_color_optical_frame',
               color_topic='/'+'/'.join(part for part in (namespace.strip('/'), name, 'color') if part),
               board=board['chessboard'])
    return cfg


def tcp_transform(offset):
    offset = np.asarray(offset, dtype=float)
    if offset.shape != (6,) or not np.isfinite(offset).all():
        raise ValueError('TCP 偏移需要六个有限数值')
    return matrix(np.r_[offset[:3], Rotation.from_euler('xyz', offset[3:]).as_quat()])


def validate_real_predictive(cfg, effector, tcp_file):
    """Requirements shared by the public entry and the resolved launch graph."""
    validate_control_mode(cfg, 'real', True)
    if effector != 'd405_connector' or not tcp_file:
        raise ValueError('预测实机跟踪需要 --effector-type d405_connector 和连接件的 --tcp-file')
    if (cfg['tracking_mode'] != 'normal_align' or not cfg.get('roll_relief')
            or not cfg.get('center_alpha_beta') or cfg.get('workpoint_feedforward')):
        raise ValueError('预测实机跟踪需要联合位置与法向配置，请使用 config/combined_follow.yaml')
    from scripts.tools.tcp_calibration.session import profile_from_file
    if not any(profile_from_file(tcp_file)['position_m']):
        raise ValueError('预测实机跟踪需要标定的连接件工作 TCP，不能使用法兰原点')


def model_camera(urdf):
    """CAD fixture. The D405 visual origin is the front face, not a measured optical centre."""
    from xml.etree import ElementTree as ET
    from servo_tracking.core import RobotModel
    root = ET.fromstring(urdf)
    origin = root.find("link[@name='d405_housing_link']/visual/origin")
    if origin is None:
        raise ValueError('D405 仿真模型缺少外壳前表面')

    def fixed(tip):
        return RobotModel(urdf, tip=tip).transforms(np.zeros(6))[0]

    tcp = fixed('tcp_link')
    connector = fixed('terminal_connector_link')
    if (not np.allclose(tcp[:3, 3], (connector @ [0., .082, -.060, 1.])[:3], atol=1e-7, rtol=0.)
            or not np.allclose(tcp[:3, 2], connector[:3, 1], atol=1e-7, rtol=0.)):
        raise ValueError('仿真 TCP 未对准模型前端圆孔中心或朝向')
    face = np.eye(4)
    face[:3, 3] = [float(x) for x in origin.attrib['xyz'].split()]
    ec = np.linalg.solve(tcp, fixed('d405_housing_link') @ face)
    return ec, SIM_FRAME, dict(source='urdf_d405_front_face', work_tcp_T_camera=ec.tolist())


def calibration(cfg, directory, sim=False, *, work_offset=(0.,)*6, urdf=None):
    if sim and urdf and 'd405_housing_link' in urdf:
        return model_camera(urdf)
    work = tcp_transform(work_offset)
    if sim:
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('y', 18, degrees=True).as_matrix()
        t[:3, 3] = [-.06, -.02, .035]
        return np.linalg.solve(work, t), SIM_FRAME, {'source': 'sim fixture', 'matrix': t.tolist()}
    if not directory:
        raise ValueError('请选择当前 TCP 与相机支架对应的 --handeye-dir')
    path = result_directory(directory)
    metadata = json.loads((path / 'session.json').read_bytes())
    expected = dict(mode='eye_in_hand', end_frame='tcp_link', base_frame='base_link',
                    camera_frame=cfg['frame'], transform='tcp_link_T_'+cfg['frame'])
    if any(metadata.get(k) != v for k, v in expected.items()):
        raise ValueError('手眼标定模式、坐标系或变换方向不匹配')
    raw = (path / 'T_end_camera.json').read_bytes()
    calibrated_tcp = tcp_transform(metadata.get('tcp_offset', [0.]*6))
    work_camera = np.linalg.solve(work, calibrated_tcp @ checked_transform(json.loads(raw)))
    return work_camera, cfg['frame'], dict(work_tcp_T_camera=work_camera.tolist(),
        calibration_tcp_offset=metadata.get('tcp_offset', [0.]*6),
        directory=str(path), sha256=hashlib.sha256(raw).hexdigest(), frame=cfg['frame'])


@dataclass(frozen=True)
class CameraTarget:
    """Optical-frame centre in metres and optional desired TCP +Z direction."""
    center: np.ndarray
    direction: np.ndarray | None = None
    two_sided: bool = False
    corners: np.ndarray | None = None
    reprojection_px: float | None = None

    def transformed(self, transform):
        rotation, offset = transform[:3, :3], transform[:3, 3]
        return replace(self, center=rotation @ self.center + offset,
                       direction=None if self.direction is None else rotation @ self.direction,
                       corners=None if self.corners is None else self.corners @ rotation.T + offset)

    def __post_init__(self):
        if self.reprojection_px is not None and not 0. <= self.reprojection_px <= 1.:
            raise ValueError('无效重投影误差')
        center = np.array(self.center, dtype=float, copy=True)
        if center.shape != (3,) or not np.isfinite(center).all() or center[2] <= 0:
            raise ValueError('目标中心或深度无效')
        object.__setattr__(self, 'center', center)
        if self.direction is not None:
            direction = np.asarray(self.direction, dtype=float)
            length = np.linalg.norm(direction)
            if direction.shape != (3,) or not np.isfinite(length) or length < 1e-8:
                raise ValueError('目标方向无效')
            object.__setattr__(self, 'direction', direction / length)
        if self.corners is not None:
            corners = np.array(self.corners, dtype=float, copy=True)
            if corners.ndim != 2 or corners.shape[1] != 3 or len(corners) < 4 or not np.isfinite(corners).all():
                raise ValueError('棋盘角点无效')
            object.__setattr__(self, 'corners', corners)


def chessboard_target(cg, cfg):
    nx, ny = cfg['pattern']
    offset = np.array([nx-1, ny-1, 0.]) * (cfg['size']/2)
    grid = np.array([[0, 0, 0], [nx-1, 0, 0], [nx-1, ny-1, 0], [0, ny-1, 0]])*cfg['size']
    corners = grid @ cg[:3, :3].T + cg[:3, 3]
    return CameraTarget(cg[:3, 3] + cg[:3, :3] @ offset, cg[:3, 2], two_sided=True, corners=corners)


@dataclass
class Goal:
    pose: np.ndarray
    center: np.ndarray
    camera_center: np.ndarray
    normal: np.ndarray | None
    alpha: float | None
    correcting: bool
    switched: bool
    viewing_cos: float | None
    corners: np.ndarray | None = None
    workpoint_velocity: np.ndarray | None = None
    angular_velocity: np.ndarray | None = None
    reprojection_px: float | None = None


def smooth_center(raw, previous_center, dt, tau):
    # Filter only measured translation in base_link; keep orientation, standoff
    # and exposure-specific camera measurements consistent with this frame.
    center = raw.center + np.exp(-dt/tau)*(previous_center-raw.center)
    pose = raw.pose.copy()
    pose[:3] += center-raw.center
    return replace(raw, center=center, pose=pose)


def approved_step_jump(previous, target, elapsed, cfg):
    """Compare full visual reference poses from the exposures associated with IK approvals."""
    dt = float(np.clip(elapsed, 0., cfg['max_age_s']))
    dp = np.linalg.norm(target[:3]-previous[:3])
    angle = np.rad2deg((Rotation.from_quat(target[3:])*Rotation.from_quat(previous[3:]).inv()).magnitude())
    linear_limit = cfg['stationary_position_m'] + dt*(
        cfg['linear_speed_mps'] + cfg['distance_m']*np.deg2rad(cfg['normal_goal_rate_deg_s']))
    angle_limit = cfg['stationary_angle_deg'] + dt*cfg['normal_goal_rate_deg_s']
    if dp > linear_limit or angle > angle_limit:
        return (f'完整视觉工作点变化超限，停止跟踪：位移 {dp*1000:.1f} mm'
                f'（上限 {linear_limit*1000:.1f} mm），转角 {angle:.1f}°'
                f'（上限 {angle_limit:.1f}°），观测间隔 {elapsed*1000:.1f} ms')
    return ''


class TargetContinuity:
    """Track one target across Guard transitions using exposure time in base_link."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.frame_mode = cfg.get('prediction', {}).get('method') == 'frame'
        self.single_pose = cfg.get('pose_source') in ('rgb_pnp', 'sim_current')
        self.metric = MetricMotion(cfg['distance_m']) if self.single_pose and not self.frame_mode else None
        self.reset()

    def reset(self):
        if self.metric is not None:
            self.metric.reset()
        self.goal = self.pending = self.last_center = None
        self.stamp = self.pending_stamp = 0.
        self.normal_stamp = None

    def update(self, candidate, stamp):
        cfg = self.cfg
        dt = stamp-self.stamp
        measured_center = candidate.center.copy()
        if self.goal is not None and 0 < dt <= cfg['tracking_loss_timeout_s']:
            # Only fresh, consistent measurements can confirm a large displacement.
            step = min(dt, cfg['center_filter_s'])
            allowance = 3*cfg['stationary_position_m'] + cfg['linear_speed_mps']*step
            if np.linalg.norm(candidate.center-self.last_center) > allowance:
                confirmed = (self.pending is not None and 0 < stamp-self.pending_stamp <= cfg['max_age_s']
                             and np.linalg.norm(candidate.center-self.pending) <= allowance)
                if not confirmed:
                    if self.metric is not None:
                        self.metric.reset()
                    self.pending, self.pending_stamp = candidate.center.copy(), stamp
                    return None
            if cfg.get('workpoint_feedforward') or uses_joint_qp(cfg):
                # Rate limits use exposure time, not a fraction of a filter time
                # constant. The jump check above still bounds a late observation.
                step = min(dt, .12)
            if self.metric is not None:
                candidate = self.metric.update(stamp, candidate)
                center = candidate.center
            elif self.frame_mode:
                # Fit approved observations once, without a preceding low-pass filter.
                center = candidate.center
            else:
                center = smooth_center(candidate, self.goal.center, step, cfg['center_filter_s']).center
            delta = center-self.goal.center
            center = self.goal.center + delta*min(1., cfg['linear_speed_mps']*step/max(np.linalg.norm(delta), 1e-12))
            old = Rotation.from_quat(self.goal.pose[3:])
            turn = (Rotation.from_quat(candidate.pose[3:])*old.inv()).as_rotvec()
            rate = cfg['normal_goal_rate_deg_s']
            if cfg.get('workpoint_feedforward') and candidate.angular_velocity is not None:
                rate = min(rate, max(36., 1.4*np.rad2deg(np.linalg.norm(candidate.angular_velocity))))
            cap = np.deg2rad(min(cfg['angular_speed_deg_s'], rate))*step
            rotation = Rotation.from_rotvec(turn*min(1., cap/max(np.linalg.norm(turn), 1e-12)))*old
            offset = rotation.as_matrix()[:, 2]*cfg['distance_m']
            if cfg.get('center_alpha_beta') and cfg['tracking_mode'] == 'normal_align':
                # Limit the standoff displacement as the trusted surface normal changes.
                previous = self.goal.center-self.goal.pose[:3]
                if candidate.normal is not None:
                    offset = cfg['distance_m']*candidate.normal
                elif self.normal_stamp is not None and 0 <= stamp-self.normal_stamp <= cfg['max_age_s']:
                    rotation = old
                    offset = previous
                delta_offset = offset-previous
                max_step = cfg['distance_m']*cap
                offset = previous+delta_offset*min(1., max_step/max(np.linalg.norm(delta_offset), 1e-12))
                offset *= cfg['distance_m']/max(np.linalg.norm(offset), 1e-12)
                if uses_joint_qp(cfg) and candidate.normal is not None:
                    # Match the orientation to the very same standoff arc.
                    # Changes of camera roll consume none of the tilt budget.
                    axis = old.as_matrix()[:, 2]
                    direction = offset/cfg['distance_m']
                    swing = np.cross(axis, direction)
                    length = np.linalg.norm(swing)
                    fraction = np.arctan2(length, axis @ direction)/max(length, 1e-12)
                    rotation = Rotation.from_rotvec(fraction*swing)*old
            pose = np.r_[center-offset, rotation.as_quat()]
            result = replace(candidate, center=center, pose=pose)
            if self.single_pose:
                if self.metric is not None and np.linalg.norm(pose[:3]-candidate.pose[:3]) > 1e-7:
                    # The rate-limited arc is different. Do not apply a
                    # derivative from the unapproved part of the motion.
                    self.metric.reset()
                result = replace(result, normal=offset/cfg['distance_m'])
        else:
            result = self.metric.update(stamp, candidate) if self.metric is not None else candidate
        if candidate.normal is not None:
            self.normal_stamp = stamp
        self.last_center, self.pending = measured_center, None
        self.goal, self.stamp = result, stamp
        return result


def stabilize_goal(raw, previous, cfg):
    """Coalesce noise against the last accepted base-frame pose, not the last raw sample."""
    if previous is None or raw.correcting != previous.correcting or raw.switched:
        return raw
    if (raw.normal is None) != (previous.normal is None):
        return raw
    distance = cfg['stationary_position_m']
    angle = np.deg2rad(cfg['stationary_angle_deg'])
    if (np.linalg.norm(raw.center-previous.center) > distance or
            np.linalg.norm(raw.pose[:3]-previous.pose[:3]) > distance or
            abs(raw.pose[3:] @ previous.pose[3:]) < np.cos(angle/2) or
            (raw.normal is not None and raw.normal @ previous.normal < np.cos(angle))):
        return raw
    # Preserve this exposure's measured tilt, depth and branch decision.
    return replace(raw, center=previous.center, normal=previous.normal, pose=previous.pose)


class TargetGeometry:
    def __init__(self, cfg, end_camera):
        self.cfg = cfg
        self.ec = checked_transform(end_camera)
        self.reset()

    def reset(self):
        self.sign = self.held_rotation = self.correcting = None

    def measure(self, be, target: CameraTarget):
        bc = be @ self.ec
        center_c = target.center
        center = bc[:3, 3] + bc[:3, :3] @ center_c
        normal = angle = viewing_cos = sign = None
        if target.direction is not None:
            viewing_cos = float(np.dot(target.direction, center_c) / np.linalg.norm(center_c))
            sign = 1
            if target.two_sided:
                sign = self.sign if self.sign is not None else (1 if viewing_cos >= 0 else -1)
                viewing_cos *= sign
                if viewing_cos < .1:
                    raise ValueError('板面侧别不明或检测法线翻转')
            normal = sign * (bc[:3, :3] @ target.direction)
            axis = np.cross(be[:3, 2], normal)
            angle = float(np.rad2deg(np.arctan2(np.linalg.norm(axis), np.dot(be[:3, 2], normal))))
        correcting = normal is not None
        switched = self.correcting is not None and self.correcting != correcting
        if correcting:
            # The shortest rotation aligns tool Z without commanding board roll.
            rotation = be[:3, :3]
            axis_norm = np.linalg.norm(axis)
            if axis_norm > 1e-8:
                rotation = Rotation.from_rotvec(axis*np.deg2rad(angle)/axis_norm).as_matrix() @ rotation
            elif angle > 90.:
                raise ValueError('工具轴与法线反向，纠偏方向不确定')
            self.held_rotation = None
        else:
            if self.held_rotation is None:
                self.held_rotation = be[:3, :3].copy()
            rotation = self.held_rotation
        self.sign, self.correcting = sign, correcting
        pose = np.r_[center - rotation[:, 2] * self.cfg['distance_m'], Rotation.from_matrix(rotation).as_quat()]
        corners = None if target.corners is None else target.corners @ bc[:3, :3].T + bc[:3, 3]
        return Goal(pose, center, center_c, normal, angle, correcting, switched, viewing_cos, corners,
                    reprojection_px=target.reprojection_px)


def forecast_vector(times, values, filtered, horizon, limit, acceleration_limit, *, current=None):
    """Fit a short local trend. Use curvature only when resolved above observation scatter."""
    if len(times) < 4:
        return filtered, np.zeros(3)
    t = np.asarray(times)-times[-1]
    span = -t[0]
    if span < .10 or np.max(np.diff(t)) > .15:
        return filtered, np.zeros(3)
    values = np.asarray(values)
    dt = t-t.mean()
    slope = dt @ (values-values.mean(axis=0)) / (dt @ dt)
    intercept = values.mean(axis=0)-t.mean()*slope
    residual = values-intercept-t[:, None]*slope
    noise = np.median(np.linalg.norm(residual, axis=1))
    acceleration = np.zeros(3)
    if len(t) >= 6 and span >= .18:
        # Remove the constant and linear components before estimating curvature.
        square = .5*dt**2
        square_slope = square @ dt / (dt @ dt)
        basis = square-square.mean()-square_slope*dt
        fitted = basis @ residual / (basis @ basis)
        scatter = np.median(np.linalg.norm(residual-basis[:, None]*fitted, axis=1))
        curvature = np.ptp(basis)*np.linalg.norm(fitted)
        weight = np.clip(1.-3*scatter/(np.sqrt(len(t))*max(curvature, 1e-12)), 0., 1.)
        acceleration = fitted*weight*min(1., acceleration_limit/max(np.linalg.norm(fitted), 1e-12))
        intercept += (.5*t.mean()**2-square.mean()+square_slope*t.mean())*acceleration
        slope -= (t.mean()+square_slope)*acceleration
        noise = np.median(np.linalg.norm(residual-basis[:, None]*acceleration, axis=1))
    travel = np.linalg.norm(slope)*span + .5*np.linalg.norm(acceleration)*span**2
    confidence = np.clip(1.-3*noise/max(travel, 1e-12), 0., 1.)
    # For a confirmed moving normal, bound extrapolation from its current
    # measurement. The low-pass baseline still governs low-confidence motion.
    origin = filtered if current is None else current
    delta = intercept + horizon*slope + .5*horizon**2*acceleration - origin
    projected = origin + delta*min(1., limit/max(np.linalg.norm(delta), 1e-12))
    prediction = filtered + confidence*(projected-filtered)
    return prediction, confidence*(slope+horizon*acceleration)


class DepthTargetGeometry:
    """Estimate board direction at exposure time in the stationary base frame."""
    def __init__(self, cfg, end_camera):
        self.raw = TargetGeometry(cfg, end_camera)
        self.tracking = TargetGeometry(cfg, end_camera)
        self.reset()

    @property
    def ec(self):
        return self.raw.ec

    @property
    def sign(self):
        return self.raw.sign

    def reset(self):
        self.raw.reset()
        self.tracking.reset()
        self.square = (SquareMotion(correlated=self.raw.cfg.get('sim_correlated_center', False))
                       if self.raw.cfg.get('square_motion') else None)
        self.square_resolved = False
        self.trend = DepthTrend() if self.raw.cfg.get('depth_trend') else None
        self.motion_samples = deque(maxlen=16)
        self.normal_motion = deque(maxlen=16)
        self.pending_normals = deque(maxlen=3)
        self.last_motion_normal = None
        self.samples = deque(maxlen=5)
        self.normal = None
        self.last_stamp = None

    def accept_motion_normal(self, stamp, normal):
        """Confirm a discontinuity on three coherent exposures before using its velocity."""
        if not self.normal_motion or not 0 < stamp-self.normal_motion[-1][0] <= self.raw.cfg['max_age_s']:
            self.normal_motion.clear()
            self.pending_normals.clear()
        if self.normal_motion:
            previous_stamp, previous = self.normal_motion[-1]
            # Permit continuous hand tilt well above the tool's angular speed.
            cone = np.deg2rad(5.+120.*(stamp-previous_stamp))
            if normal @ previous < np.cos(cone):
                if self.pending_normals:
                    last_stamp, last = self.pending_normals[-1]
                    if stamp-last_stamp > .1 or normal @ last < np.cos(np.deg2rad(8.)):
                        self.pending_normals.clear()
                self.pending_normals.append((stamp, normal))
                if len(self.pending_normals) < 3:
                    return False
                self.normal_motion.clear()
                self.samples.clear()
                self.normal = None
        self.pending_normals.clear()
        self.normal_motion.append((stamp, normal))
        while stamp-self.normal_motion[0][0] > .48:
            self.normal_motion.popleft()
        return True

    def moving_normal(self):
        """Estimate direction at exposure only for consistent, resolved depth motion."""
        fast = uses_joint_qp(self.raw.cfg)
        if len(self.normal_motion) < (4 if fast else 6):
            return self.normal
        times, normals = zip(*list(self.normal_motion)[-10:])
        t = np.asarray(times)-times[-1]
        # One late/missing pair used to freeze the tilt for ten *subsequent*
        # exposures. Use the actual irregular timestamps only for a coherent
        # local arc. A long break still clears history in accept_motion_normal.
        gap = np.max(np.diff(t)) > .10
        if -t[0] < (.09 if fast else .15) or (gap and not fast):
            return self.normal
        points = np.asarray(normals)
        design = np.column_stack((np.ones(len(t)), t, .5*t*t))
        coefficients = np.linalg.lstsq(design, points, rcond=None)[0]
        fitted = design @ coefficients
        noise = np.max(np.linalg.norm(points-fitted, axis=1))
        travel = np.linalg.norm(np.ptp(fitted, axis=0))
        # Require movement over multiple frames, reject isolated endpoint spikes.
        if fast:
            # A fitted normal is useful in slow starts too. Trust only
            # coherent movement across several exposures, not a depth spike.
            recent = points[-4:]
            change = np.diff(recent, axis=0)
            coherent = np.count_nonzero(change @ (recent[-1]-recent[0]) > 0.) >= 2
            if coherent and -t[-4] <= .32 and np.linalg.norm(recent[-1]-recent[0]) > np.deg2rad(.008):
                local = np.linalg.lstsq(design[-4:], recent, rcond=None)[0]
                scatter = np.max(np.linalg.norm(design[-4:] @ local-recent, axis=1))
                if scatter < np.deg2rad(.012) and np.linalg.norm(local[1]) < np.deg2rad(35.):
                    return local[0]/np.linalg.norm(local[0])
        if gap and (noise > np.deg2rad(.06) or np.linalg.norm(coefficients[1]) > np.deg2rad(35.)):
            return self.normal
        threshold = max(np.deg2rad(.35), 5.*noise)
        weight = np.clip(travel/threshold-1., 0., 1.)
        estimate = self.normal+weight*(fitted[-1]-self.normal)
        return estimate/np.linalg.norm(estimate)

    def center_goal(self, be, target, rotation):
        bc = be @ self.ec
        center = bc[:3, :3] @ target.center + bc[:3, 3]
        corners = None if target.corners is None else target.corners @ bc[:3, :3].T + bc[:3, 3]
        pose = np.r_[center-self.raw.cfg['distance_m']*rotation[:, 2], Rotation.from_matrix(rotation).as_quat()]
        return Goal(pose, center, target.center, None, None, False, False, None, corners)

    def measure_pair(self, be, target, stamp):
        raw = self.raw.measure(be, target)
        max_age = self.raw.cfg['max_age_s']
        if self.samples and (stamp <= self.samples[-1][0] or stamp-self.samples[-1][0] > max_age):
            self.reset()
            raw = self.raw.measure(be, target)
        while self.samples and stamp-self.samples[0][0] > max_age:
            self.samples.popleft()
        direction = None
        coupled = self.raw.cfg.get('workpoint_feedforward', False)
        normal_ok = raw.normal is not None and (not (coupled or self.raw.cfg.get('center_alpha_beta')) or self.accept_motion_normal(stamp, raw.normal))
        if normal_ok:
            self.samples.append((stamp, raw.normal))
            if len(self.samples) >= 3:
                median = np.median([n for _, n in self.samples], axis=0)
                length = np.linalg.norm(median)
                if length > .5:
                    estimate = median/length
                    if self.normal is not None and stamp-self.last_stamp <= max_age:
                        if self.raw.cfg.get('center_alpha_beta'):
                            # A noisy depth plane can rotate the offset TCP about
                            # an otherwise fixed centre. Compare the median to
                            # the last trusted direction, in units of scatter.
                            normals = np.array([n for _, n in self.samples])
                            scatter = np.median(np.linalg.norm(normals-estimate, axis=1))
                            band = max(np.deg2rad(self.raw.cfg['stationary_angle_deg']), 2.*scatter)
                            if np.linalg.norm(estimate-self.normal) <= band:
                                estimate = self.normal
                        weight = -np.expm1(-(stamp-self.last_stamp)/self.raw.cfg['normal_filter_s'])
                        estimate = self.normal + weight*(estimate-self.normal)
                    length = np.linalg.norm(estimate)
                    if length > .5:
                        self.normal, self.last_stamp = estimate/length, stamp
        resolved = None
        self.square_resolved = False
        if self.square is not None and self.trend is not None and not target.two_sided:
            axis = square_axis(target.corners, target.direction)
            if axis is not None:
                normal_ok = True
                axis = (be @ self.ec)[:3, :3] @ axis
                estimate = self.square.update(stamp, raw.center, axis)
                self.normal_motion.clear()
                self.normal_motion.append((stamp, axis))
                self.normal, self.last_stamp = axis, stamp
                if estimate is not None:
                    p, v, a, n, w, alpha = estimate
                    self.square_resolved = True
                    self.trend.rates = p, v, a, w, alpha
                    self.trend.last = stamp, p, v, n, w
                    self.trend.confidence = float(np.linalg.norm(v) > .008 or np.linalg.norm(w) > .045)
                    self.normal = resolved = n
        if self.trend is not None and resolved is None:
            if normal_ok:
                resolved = self.trend.update(stamp, raw)
            elif raw.normal is None:
                self.trend = DepthTrend()
            else:
                # An isolated rejected plane contributes no velocity. Keep the
                # last valid samples until the normal gap check expires.
                self.trend.rates = None
        if raw.normal is not None and self.normal is not None and stamp-self.last_stamp <= max_age:
            normal = self.normal
            if normal_ok and self.raw.cfg.get('motion_normal_fit') and not coupled:
                # Keep the low-pass state aligned on return to stationary
                # tracking instead of jumping back to a delayed estimate.
                self.normal = normal = self.moving_normal() if resolved is None else resolved
            direction = (be @ self.ec)[:3, :3].T @ normal
        # Keep the current centre and corners even while direction is unconfirmed.
        center = target.center
        lead = self.raw.cfg.get('motion_lead_s', 0.)
        workpoint_velocity = angular_velocity = None
        if (lead or coupled) and direction is not None:
            if self.motion_samples and not 0 < stamp-self.motion_samples[-1][0] <= .15:
                self.motion_samples.clear()
            self.motion_samples.append((stamp, raw.center, raw.normal))
            while self.motion_samples and stamp-self.motion_samples[0][0] > .48:
                self.motion_samples.popleft()
            times, centers, normals = zip(*self.motion_samples)
            # Predictions are bounded corrections to this exposure. The resulting
            # pose still needs the ordinary IK, workspace, Guard and freshness checks.
            bc = be @ self.ec
            predicted, center_rate = forecast_vector(times, centers, raw.center, lead, .018, .45)
            center = bc[:3, :3].T @ (predicted-bc[:3, 3])
            if coupled:
                normal_times, normals = zip(*self.normal_motion)
            else:
                normal_times = times
            if normal_ok:
                origin = self.normal
                if coupled and len(normals) >= 4:
                    span = normal_times[-1]-normal_times[0]
                    if span >= .15:
                        speed = np.linalg.norm(normals[-1]-normals[0])/span
                        blend = np.clip((speed-np.deg2rad(20.))/np.deg2rad(25.), 0., 1.)
                        origin = self.normal + blend*(raw.normal-self.normal)
                normal, normal_rate = forecast_vector(normal_times, normals, self.normal, lead, .16, 2.,
                                                      current=origin)
            else:
                normal = self.normal.copy() if self.last_motion_normal is None else self.last_motion_normal.copy()
                normal_rate = np.zeros(3)
            normal /= np.linalg.norm(normal)
            self.last_motion_normal = normal.copy()
            direction = bc[:3, :3].T @ normal
            if coupled:
                angular_velocity = np.cross(normal, normal_rate)
                tangent = np.cross(angular_velocity, normal)
                workpoint_velocity = center_rate-self.raw.cfg['distance_m']*tangent
        elif lead or coupled:
            self.motion_samples.clear()
        trusted = replace(target, center=center, direction=direction, two_sided=False)
        goal = self.tracking.measure(be, trusted)
        return raw, replace(goal, workpoint_velocity=workpoint_velocity, angular_velocity=angular_velocity)


def workspace_reason(position, cfg, radius):
    if not np.isfinite(position).all():
        return '目标位置无效'
    if cfg['workspace_min_m'] is not None:
        for name, p, low, high in zip('XYZ', position, cfg['workspace_min_m'], cfg['workspace_max_m']):
            if p < low or p > high:
                return f'工作空间 {name}{"下" if p < low else "上"}限'
    if np.linalg.norm(position) > radius:
        return '超出机械臂几何可达半径'
    return ''


class WristReach:
    """Triangle-inequality bounds from shoulder pivot to the last wrist pivot."""
    def __init__(self, model):
        first = next(i for i, (_, _, index) in enumerate(model.chain) if index is not None)
        last = max(i for i, (_, _, index) in enumerate(model.chain) if index is not None)
        base_shoulder = np.eye(4)
        for t, _, _ in model.chain[:first+1]:
            base_shoulder = base_shoulder @ t
        lengths = [np.linalg.norm(t[:3, 3]) for t, _, _ in model.chain[first+1:last]]
        self.shoulder = base_shoulder[:3, 3]
        flange_tcp = np.eye(4)
        for t, _, _ in model.chain[last+1:]:
            flange_tcp = flange_tcp @ t
        self.tcp_flange = np.linalg.inv(flange_tcp)
        origin, axis, _ = model.chain[last]
        offset = origin[:3, :3].T @ origin[:3, 3]
        self.axial_offset = axis * np.dot(axis, offset)
        # The axial component is invariant under the last joint's rotation.
        # Allow the full unknown perpendicular offset in both bounds.
        slack = np.linalg.norm(offset-self.axial_offset) + 1e-6
        self.outer = sum(lengths) + slack
        self.inner = max(0., 2*max(lengths)-sum(lengths)-slack)

    def reason(self, pose):
        flange = matrix(pose) @ self.tcp_flange
        wrist = flange[:3, 3] - flange[:3, :3] @ self.axial_offset
        length = np.linalg.norm(wrist-self.shoulder)
        if length > self.outer:
            return '腕心超出几何可达半径，请向肩部移回'
        if length < self.inner:
            return '腕心小于几何可达半径，请向肩部外移'
        return ''


def approach_locked_plane(previous, locked, dt, cfg):
    """Approach the averaged lock with the same exposure-time arc as a live plane."""
    if previous is None or not 0 < dt <= cfg['max_age_s']:
        return locked
    old = Rotation.from_quat(previous.pose[3:])
    turn = (Rotation.from_quat(locked.pose[3:])*old.inv()).as_rotvec()
    angle = np.linalg.norm(turn)
    cap = np.deg2rad(min(cfg['normal_goal_rate_deg_s'], cfg['angular_speed_deg_s']))*dt
    shift = locked.center-previous.center
    distance = np.linalg.norm(shift)
    step = cfg['linear_speed_mps']*dt
    if angle <= cap and distance <= step:
        return locked
    rotation = Rotation.from_rotvec(turn*min(1., cap/max(angle, 1e-12)))*old
    axis = rotation.as_matrix()[:, 2]
    center = previous.center + shift*min(1., step/max(distance, 1e-12))
    pose = np.r_[center-cfg['distance_m']*axis, rotation.as_quat()]
    return replace(locked, pose=pose, center=center, normal=axis)


class StillBoard:
    """Coalesce real depth noise before differentiating the offset workpoint."""

    def __init__(self, cfg):
        self.distance = cfg['stationary_position_m']
        self.angle = np.deg2rad(cfg['stationary_angle_deg'])
        self.max_gap = min(.12, cfg['max_age_s'])
        self.noisy = cfg.get('depth_trend', False)
        self.standoff = cfg['distance_m'] if self.noisy else None
        self.samples = deque(maxlen=13)
        self.reset()

    def reset(self):
        self.samples.clear()
        self.anchor = None
        self.hold_scattered = False
        self.axis_history = deque(maxlen=30)
        self.lock_axes = []
        self.tilt_votes = 0

    def update(self, stamp, raw, goal):
        if goal.switched or raw.normal is None or goal.normal is None:
            self.reset()
            return goal
        if self.samples and not 0 < stamp-self.samples[-1][0] <= self.max_gap:
            self.reset()
        if self.noisy:
            self.axis_history.append(raw.normal)
        self.samples.append((stamp, raw.center, raw.normal, goal.normal))
        if len(self.samples) < 13 or stamp-self.samples[0][0] < .30:
            return goal
        _, centers, normals, axes = zip(*self.samples)
        centers, normals, axes = map(np.asarray, (centers, normals, axes))
        norm = np.linalg.norm
        # Filtered axes can still have a several-degree range with D405 noise.
        # Only accept overlapping group estimates, testing raw tilt separately.
        angle = self.angle
        scattered = self.noisy and norm(np.std(normals, axis=0)) > 1.5*self.angle
        if self.noisy and len(self.axis_history) >= 20:
            # Resolve slow rotation independently of centre displacement.
            history = np.asarray(self.axis_history)
            changed = norm(history[-10:].mean(0)-history[:10].mean(0)) > .065
            self.tilt_votes = min(3, self.tilt_votes+1) if changed else 0
            if self.tilt_votes == 3:
                self.reset()
                return goal
        if self.hold_scattered:
            # A single noisy fit cannot unlock a stationary plane. Respond
            # immediately to a large displacement, or to consistent drift
            # against the original centre and tool axis (never a moving lock).
            delta = centers[-2:]-self.center
            if (norm(delta[-1]) > 2*self.distance
                    or delta[0] @ delta[1] > self.distance**2
                    or norm(centers[-9:].mean(0)-self.center) > .55*self.distance
                    or norm(normals[-9:].mean(0)-self.normal) > 4*self.angle
                    or norm(normals[-3:].mean(0)-self.normal) > 6*self.angle):
                self.reset()
                return goal
            # A 13-frame lock can be stable but biased. Refine once after
            # uninterrupted rest. Keep the original release tests above,
            # so a slowly moving board cannot pull the lock along with it.
            if len(self.lock_axes) < 60:
                self.lock_axes.append(raw.normal.copy())
                if len(self.lock_axes) == 60:
                    axis = np.mean(self.lock_axes, axis=0)
                    axis /= norm(axis)
                    z = self.anchor.normal
                    if np.cos(3*self.angle) < z @ axis and norm(z-axis)*self.standoff > .001:
                        cross = np.cross(z, axis)
                        delta = Rotation.from_rotvec(cross*np.arcsin(norm(cross))/norm(cross))
                        rotation = delta*Rotation.from_quat(self.anchor.pose[3:])
                        pose = np.r_[self.center-axis*self.standoff, rotation.as_quat()]
                        self.anchor = replace(self.anchor, pose=pose, normal=axis)
            return replace(goal, center=self.anchor.center, pose=self.anchor.pose, normal=self.anchor.normal)
        if scattered:
            angle *= 3.
        if self.noisy:
            # Even a quiet reversal has curvature. Reject a moving centre
            # using disjoint means, well before it crosses the hold radius.
            limit = .0016 if scattered else .00045
            if norm(centers[-5:].mean(0)-centers[:5].mean(0)) > limit:
                self.reset()
                return goal
        if self.anchor is None:
            # Compare disjoint groups. A short reversal must not look like rest.
            if (norm(np.ptp(centers, axis=0)) > 2.5*self.distance or
                    norm(centers[-5:].mean(0)-centers[:5].mean(0)) > .6*self.distance or
                    norm(np.ptp(axes, axis=0)) > angle or
                    norm(normals[-5:].mean(0)-normals[:5].mean(0)) > (angle if scattered else 2*self.angle)):
                return goal
            self.anchor = goal
            self.center = centers.mean(0)
            self.normal = normals.mean(0)
            if scattered:
                if len(self.axis_history) >= 20:
                    self.normal = np.mean(self.axis_history, axis=0)
                # Use the same averaged plane for position and orientation.
                axis = self.normal/norm(self.normal)
                rotation = Rotation.from_quat(goal.pose[3:])
                z = rotation.as_matrix()[:, 2]
                cross = np.cross(z, axis)
                if z @ axis < np.cos(angle):
                    self.reset()
                    return goal
                delta = Rotation.from_rotvec(cross*np.arcsin(norm(cross))/max(norm(cross), 1e-12))
                pose = np.r_[self.center-axis*self.standoff, (delta*rotation).as_quat()]
                self.anchor = replace(goal, center=self.center, normal=axis, pose=pose)
                self.hold_scattered = True
                self.lock_axes = list(normals.copy())
        # Reference the original lock, never a rolling mean that can follow drift.
        delta = centers[-2:]-self.center
        if (norm(delta[-1]) > 2*self.distance or
                (delta[0] @ delta[1] > self.distance**2) or
                norm(centers[-5:].mean(0)-self.center) > .65*self.distance or
                norm(axes[-1]-self.anchor.normal) > angle or
                norm(normals[-5:].mean(0)-self.normal) > 3*self.angle):
            self.reset()
            return goal
        return replace(goal, center=self.anchor.center, pose=self.anchor.pose, normal=self.anchor.normal)


class DepthTrend:
    """Estimate only resolved motion in noisy depth; never extrapolate across gaps."""
    def __init__(self):
        self.samples = deque(maxlen=24)
        self.rates = None
        self.last = None
        self.quiet_axis = None
        self.confidence = 0.

    def update(self, stamp, raw):
        self.rates = None
        if raw.normal is None:
            self.samples.clear()
            self.last = None
            return None
        if self.samples:
            t, p, n = self.samples[-1]
            if (not 0 < stamp-t <= .12 or np.linalg.norm(p-raw.center) > .025
                    or n @ raw.normal < .94):
                self.samples.clear()
                self.last = None
        if not self.samples:
            self.quiet_axis = None
            self.confidence = 0.
            self.tilt_until = stamp
            self.tilt_votes = 0
            self.axis_count = 0
        self.samples.append((stamp, raw.center, raw.normal))
        while stamp-self.samples[0][0] > .66:
            self.samples.popleft()
        if len(self.samples) < 6 or stamp-self.samples[0][0] < .15:
            return None
        times, centers, normals = zip(*self.samples)
        t = np.asarray(times)-stamp
        n = np.asarray(normals)
        # Second differences distinguish depth scatter from sustained tilt.
        if np.median(np.linalg.norm(np.diff(n, n=2, axis=0), axis=1)) < np.deg2rad(1.):
            return None
        # Robust regularized normal fit. Speed and acceleration from a short
        # polynomial on raw normals would amplify noise by 1/dt and 1/dt².
        A = np.column_stack((np.ones_like(t), t))
        coeff = np.linalg.lstsq(A, n, rcond=None)[0]
        residual = np.linalg.norm(n-A@coeff, axis=1)
        w = np.minimum(1., .08/np.maximum(residual, 1e-9))[:, None]
        X = np.column_stack((A, .5*t*t))
        normal, slope, bend = np.linalg.lstsq(np.vstack((w*X, [0., 0., .115])),
            np.vstack((w*n, np.zeros(3))), rcond=None)[0]
        normal /= np.linalg.norm(normal)
        slope -= normal*(normal @ slope)
        slope *= min(1., .45/max(1e-9, np.linalg.norm(slope)))
        # Translation alone must not induce a tilt at the standoff. Test the
        # direction independently of centre speed, in the fixed base frame.
        mean = np.average(n, axis=0, weights=w[:, 0])
        mean /= np.linalg.norm(mean)
        # A normal difference at one frame can be far larger than a
        # physical tilt. Confirm it using disjoint means, without ever
        # differentiating a single noisy plane or reading trajectory data.
        if self.quiet_axis is None:
            self.quiet_axis = mean
        count = min(9, len(n)//2)
        recent = n[-count:].mean(0)
        change = np.linalg.norm(recent-n[:count].mean(0))
        drift = np.linalg.norm(recent-self.quiet_axis)
        # Compare the displacement of the two centroids to the uncertainty
        # of their difference. Keep the same position/velocity model through a turn.
        sigma = max(.009, np.median(residual)/np.sqrt(count))
        evidence = max(change, drift)
        # Require persistence above the two-group noise floor. Once
        # resolved, retain the motion model across short zero crossings.
        significant = len(n) >= 12 and evidence > max(.037, 3.1*sigma)
        self.tilt_votes = min(3, self.tilt_votes+1) if significant else 0
        if self.tilt_votes >= 3:
            self.tilt_until = stamp+.52
        dt = t[-1]-t[-2]
        strength = float(stamp < self.tilt_until)
        self.confidence += (strength-self.confidence)*(-np.expm1(-dt/(.045 if strength else .14)))
        weight = self.confidence
        quiet = weight < .025
        if quiet:
            # Average only during the unresolved state. Do not drag the
            # stationary estimate after a resolved turn.
            if not self.axis_count:
                self.axis_count = len(n)
            else:
                self.axis_count = min(60, self.axis_count+1)
                self.quiet_axis += (n[-1]-self.quiet_axis)/self.axis_count
        else:
            self.axis_count = 0
            self.quiet_axis = mean.copy()
        self.quiet_axis /= np.linalg.norm(self.quiet_axis)
        normal = self.quiet_axis + weight*(normal-self.quiet_axis)
        normal /= np.linalg.norm(normal)
        slope *= weight
        bend *= weight
        if quiet:
            slope.fill(0.)
            bend.fill(0.)
        # Depth centre has substantially lower scatter. Penalise curvature
        # for short baselines, while allowing a continuous reversal.
        u = t[-16:]
        points = np.asarray(centers)[-len(u):]
        B = np.column_stack((np.ones_like(u), u, .5*u*u))
        line = np.linalg.lstsq(B[:, :2], points, rcond=None)[0]
        curve = np.linalg.lstsq(B, points, rcond=None)[0]
        # Orthogonal curvature evidence in metres. Only spend acceleration
        # on a change that exceeds the residual scatter of the centre fit.
        residual = points-B@curve
        noise = max(.0005, np.linalg.norm(residual)/np.sqrt(len(u)-3))
        evidence = np.linalg.norm(B@curve-B[:, :2]@line)/noise
        resolved = np.clip((evidence-1.1)/1.35, 0., 1.) if len(u) >= 9 else 0.
        center, speed = line+resolved*(curve[:2]-line)
        accel = resolved*curve[2]
        if np.linalg.norm(center-raw.center) > .006:
            return None
        # Smooth innovations against the preceding prediction, so the trim
        # attenuates scatter without delaying a constant velocity trajectory.
        if self.last and 0 < stamp-self.last[0] < .12:
            previous, p, v, direction, angular = self.last
            dt = stamp-previous
            def blend(prediction, value, tau):
                return prediction+(-np.expm1(-dt/tau))*(value-prediction)
            center = blend(p+dt*v, center, .055)
            speed = blend(v+dt*accel, speed, .055)
            normal = blend(direction+dt*angular, normal, .065) if not quiet else normal
            normal /= np.linalg.norm(normal)
            slope = blend(angular, slope, .075) if not quiet else slope
            slope -= normal*(slope @ normal)
        self.last = stamp, center, speed, normal, slope
        self.rates = (center, speed, accel, slope, bend)
        return normal
