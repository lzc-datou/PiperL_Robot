"""Load visit settings and resolve calibration/scene inputs before starting ROS."""
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.piperl.robot_model import PASSIVE_EFFECTORS
from scripts.piperl.simulation_zero import rebase_joint6, simulated_joints
from scripts.task.common.schema import (
    JOINTS, mapping, number as finite_number, read_yaml, validate_config, validate_scene, vector as yaml_vector)
from scripts.task.servo_tracking.core import RobotModel, load_config, vector
from scripts.tools.handeye_calibration.quality import checked_transform
from scripts.tools.tcp_calibration.session import profile_from_file
from scripts.tools.tcp_calibration.solver import moveit_offset

HERE = Path(__file__).resolve().parent
DEFAULT = HERE/'config/config.yaml'
SERVO = HERE.parent/'servo_tracking/config/config.yaml'


def offset_matrix(offset):
    transform = np.eye(4)
    transform[:3, 3] = offset[:3]
    transform[:3, :3] = Rotation.from_euler('xyz', offset[3:]).as_matrix()
    return transform


def tool_offset(path, fallback):
    if path is None:
        return vector(fallback, 6)
    profile = read_yaml(path)
    if not isinstance(profile, dict):
        raise ValueError('TCP 文件需要参数映射')
    if 'tcp_offset' in profile:
        return vector(profile['tcp_offset'], 6)
    if 'position_m' in profile or 'samples' in profile:
        return vector(moveit_offset(profile_from_file(path)), 6)
    p = vector(profile.get('translation_m'), 3)
    q = vector(profile.get('orientation_xyzw'), 4)
    if not np.isclose(np.linalg.norm(q), 1., atol=1e-5):
        raise ValueError('TCP 四元数必须为单位四元数')
    return np.r_[p, Rotation.from_quat(q).as_euler('xyz')]


def handeye(path, frame, offset, sim):
    if sim:
        reference_camera = np.eye(4)
        metadata = {'source': 'sim fixture', 'camera_frame': frame}
    else:
        raw = Path(path).read_bytes()
        session = json.loads(Path(path).with_name('session.json').read_bytes())
        expected = dict(mode='eye_in_hand', base_frame='base_link', end_frame='tcp_link',
                        camera_frame=frame, transform='tcp_link_T_'+frame)
        if any(session.get(k) != v for k, v in expected.items()):
            raise ValueError('手眼标定坐标系、方向或相机帧与配置不一致')
        if 'tcp_offset' in session and np.any(vector(session['tcp_offset'], 6)):
            raise ValueError('请选择以零偏移 tcp_link 为参考的手眼标定会话')
        reference_camera = checked_transform(json.loads(raw))
        metadata = {'source': str(path), 'sha256': hashlib.sha256(raw).hexdigest(), **expected}
    # In the PiPER-L xacro the zero-offset TCP coincides with the flange.
    # Transform the same calibrated optical frame into the active work TCP.
    tcp_camera = np.linalg.inv(offset_matrix(offset)) @ reference_camera
    metadata.update(zero_tcp_T_camera=reference_camera.tolist(), work_tcp_T_camera=tcp_camera.tolist())
    return tcp_camera, metadata


def observation(path):
    if path is None:
        return None
    raw = read_yaml(path)
    document = validate_config(raw)
    if len(document['points']) != 1 or document['points'][0]['type'] != 'joint':
        raise ValueError('观察位应是监控工具导出的一条关节点位')
    measured = raw.get('capture', {})
    q = document['points'][0]['joints_rad']
    if (measured.get('valid_at_capture') is not True or measured.get('joint_names') != JOINTS
            or not np.allclose(vector(measured.get('joint_positions_rad'), 6), q, rtol=0., atol=1e-7)):
        raise ValueError('观察位缺少一致的实测六轴快照与关节顺序')
    return dict(q=q, kinematics_sha256=measured.get('kinematics_sha256'))


def check_observation(settings, robot_description, *, initial_joints=None, joint6_offset=0.):
    capture = settings['observation']
    model = RobotModel(robot_description)
    if capture is not None and capture['kinematics_sha256']:
        # The snapshot uses the real joint coordinates and may have another TCP.
        urdf = ET.fromstring(robot_description)
        if joint6_offset:
            rebase_joint6(urdf.find("joint[@name='joint6']"), -joint6_offset)
            model_hash = RobotModel(ET.tostring(urdf, encoding='unicode')).kinematics_sha256()
        else:
            model_hash = model.kinematics_sha256()
        tcp = urdf.find("./joint[@name='tcp_joint']/origin")
        tcp.attrib.update(xyz='0 0 0', rpy='0 0 0')
        base_model = RobotModel(ET.tostring(urdf, encoding='unicode'))
        if capture['kinematics_sha256'] not in (model_hash, base_model.kinematics_sha256()):
            raise ValueError('示教快照与当前 PiPER-L 运动学模型不匹配')
    if capture is not None:
        return model.check_joints(simulated_joints(settings['observation_q'], joint6_offset))
    q = settings['observation_q'] if initial_joints is None else initial_joints
    return model.check_joints(q)


def depth_range(value, name):
    low, high = yaml_vector(value, 2, name)
    if not 0 < low < high:
        raise ValueError(f'{name} 需要递增的正深度范围')
    return [low, high]


def simulation_layout(value, default_size):
    if not isinstance(value, list):
        raise ValueError('sim_boards 需要板位列表')
    seen = set()
    result = []
    for item in value:
        mapping(item, 'sim_boards', ('id', 'position_m', 'rpy_deg', 'size_m'))
        marker = item.get('id')
        if type(marker) is not int or marker < 0 or marker in seen:
            raise ValueError('仿真板号需要唯一的非负整数')
        seen.add(marker)
        result.append(dict(id=marker, position_m=yaml_vector(item.get('position_m'), 3, 'position_m'),
                           rpy_deg=yaml_vector(item.get('rpy_deg'), 3, 'rpy_deg'),
                           size_m=finite_number(item.get('size_m', default_size), 'size_m', minimum=1e-6)))
    return result


def global_configuration(options, directory, offset):
    if options['reference_frame'] not in ('base_link', 'link6'):
        raise ValueError('全局相机 reference_frame 支持 base_link 或法兰 link6')
    for field in ('image_topic', 'info_topic', 'aligned_depth_topic'):
        name = options[field]
        if field == 'aligned_depth_topic' and name is None:
            continue
        if not isinstance(name, str) or not name.startswith('/') or len(name) < 2:
            raise ValueError(f'global_camera.{field} 需要绝对 ROS 话题名')
    frame = options['frame_id']
    if not isinstance(frame, str) or not frame.strip() or frame.startswith('/'):
        raise ValueError('global_camera.frame_id 需要光学坐标系名称')
    extrinsic = options['extrinsic_file']
    if not isinstance(extrinsic, str) or not extrinsic:
        raise ValueError('请填写 global_camera.extrinsic_file')
    path = (directory/Path(extrinsic).expanduser()).resolve()
    calibration = mapping(read_yaml(path), '全局相机外参', ('reference_frame', 'camera_frame', 'transform'))
    if calibration.get('reference_frame') != options['reference_frame'] or calibration.get('camera_frame') != frame:
        raise ValueError('全局相机外参与配置中的参考坐标系或光学坐标系不一致')
    transform = checked_transform(calibration.get('transform'))
    parent = options['reference_frame']
    if parent == 'link6':
        transform = np.linalg.inv(offset_matrix(offset)) @ transform
        parent = 'tcp_link'
    return dict(options, extrinsic_file=str(path), parent_frame=parent, parent_T_camera=transform.tolist(),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def settings_file(path, mode):
    path = Path(path).expanduser().resolve()
    settings = read_yaml(DEFAULT)
    override = read_yaml(path)
    if not isinstance(override, dict):
        raise ValueError('任务配置必须为映射')
    unknown = override.keys()-settings.keys()
    if unknown:
        raise ValueError(f'未知任务设置 {", ".join(sorted(unknown))}')
    global_defaults = settings['global_camera']
    settings.update(override)
    if settings['effector_type'] not in PASSIVE_EFFECTORS:
        raise ValueError('effector_type 必须为 none 或 d405_connector')
    options = dict(global_defaults, **mapping(settings['global_camera'], 'global_camera', global_defaults))
    options['depth_range_m'] = depth_range(options['depth_range_m'], 'global_camera.depth_range_m')
    for name in ('depth_scale_m', 'max_reprojection_error_px'):
        options[name] = finite_number(options[name], f'global_camera.{name}', minimum=1e-9)
    settings['global_camera'] = options
    for name in ('handeye_file', 'tcp_file', 'observation_file', 'scene_file', 'servo_config'):
        value = settings[name]
        if value:
            settings[name] = str((path.parent/Path(value).expanduser()).resolve())
    if mode == 'real':
        missing = [name for name in ('handeye_file', 'observation_file', 'scene_file') if not settings[name]]
        if missing:
            raise ValueError(f'请填写实机配置 {", ".join(missing)}')
        if not settings['tcp_file'] and not settings['servo_config']:
            raise ValueError('请指定工作 TCP 标定文件或已确认 TCP 的 servo_config')
        if not settings['dictionary']:
            raise ValueError('请填写实物板的打印字典')
        if settings['marker_size_m'] is None:
            raise ValueError('请填写实际打印的 ArUco 黑色码边长 marker_size_m')
    settings['dictionary'] = settings['dictionary'] or 'DICT_5X5_1000'
    size = settings['marker_size_m']
    settings['marker_size_m'] = finite_number(.05 if size is None else size, 'marker_size_m', minimum=1e-6)
    ids = settings['ids']
    if (not isinstance(ids, list) or not 1 <= len(ids) <= 4 or any(type(i) is not int or i < 0 for i in ids)
            or len(set(ids)) != len(ids)):
        raise ValueError('ids 应包含一至四个不同的非负板号')
    if mode == 'sim':
        settings['sim_boards'] = simulation_layout(settings['sim_boards'], settings['marker_size_m'])
        if settings['sim_global_pose'] is not None:
            settings['sim_global_pose'] = yaml_vector(settings['sim_global_pose'], 6, 'sim_global_pose')
    for name in ('confirm_window_frames', 'confirm_min_frames', 'min_depth_points'):
        if type(settings[name]) is not int or settings[name] < 3:
            raise ValueError(f'{name} 应为至少为 3 的整数')
    if settings['confirm_min_frames'] > settings['confirm_window_frames']:
        raise ValueError('确认帧数超过观测窗口')
    for name in ('target_distance_m', 'approach_distance_m', 'speed_scale', 'vision_timeout_s',
                 'max_feedback_gap_s', 'rgbd_slop_s', 'plane_residual_m',
                 'plane_inlier_fraction', 'confirm_max_span_s', 'confirm_position_m',
                 'confirm_angle_deg', 'filter_s', 'refine_position_m', 'refine_normal_deg',
                 'local_position_deadband_m', 'local_angle_deadband_deg',
                 'local_reference_acceleration_mps2', 'local_reference_angular_acceleration_deg_s2',
                 'distance_tolerance_m', 'lateral_tolerance_m', 'angle_tolerance_deg', 'settle_s',
                 'observation_wait_s', 'local_timeout_s', 'depth_scale_m', 'view_margin_px'):
        number = settings[name]
        if isinstance(number, bool) or not isinstance(number, (int, float)) or not np.isfinite(number) or number <= 0:
            raise ValueError(f'{name} 应为有限正数')
    settings['depth_range_m'] = depth_range(settings['depth_range_m'], 'depth_range_m')
    if not .1 <= settings['speed_scale'] <= 1. or settings['plane_inlier_fraction'] > 1.:
        raise ValueError('运动速度或平面内点比例无效')
    if settings['approach_distance_m'] <= settings['target_distance_m'] + settings['distance_tolerance_m']:
        raise ValueError('预接近点应留出局部接近行程')
    if settings['local_timeout_s'] <= settings['vision_timeout_s']+settings['settle_s']:
        raise ValueError('局部阶段超时应覆盖视觉超时与停稳窗口')
    if (settings['local_position_deadband_m'] >= settings['lateral_tolerance_m']
            or settings['local_position_deadband_m'] >= settings['distance_tolerance_m']
            or settings['local_angle_deadband_deg'] >= settings['angle_tolerance_deg']):
        raise ValueError('局部目标死区应小于对准到位容差')
    if not isinstance(settings['camera_topic'], str) or not settings['camera_topic'].startswith('/'):
        raise ValueError('相机话题前缀须使用绝对 ROS 名称')
    return settings


def prepare(path, mode, preview):
    settings = settings_file(path, mode)
    servo = load_config(settings['servo_config'] or SERVO)
    offset = tool_offset(settings['tcp_file'], servo['tcp_offset'])
    frame = settings['camera_frame'] if mode == 'real' else 'aruco_sim_color_optical_frame'
    tcp_camera, calibration = handeye(settings['handeye_file'], frame, offset, mode == 'sim')
    if mode == 'real':
        options = global_configuration(settings['global_camera'], Path(path).expanduser().resolve().parent, offset)
        if options['image_topic'] == settings['camera_topic'].rstrip('/')+'/color/image_raw':
            raise ValueError('全局相机和腕部相机需要独立的彩色流')
        settings['global_camera'] = options
    scene_file = settings['scene_file']
    scene = {'enabled': False, 'objects': []}
    attached = []
    if scene_file:
        # Reuse the project's primitive schema in both fixed and attached frames.
        raw = read_yaml(scene_file)
        scene = validate_scene({k: v for k, v in raw.items() if k != 'attached'}, 'base_link')
        attached = validate_scene({'enabled': True, 'objects': raw.get('attached', [])},
                                  'tcp_link')['objects']
    if mode == 'real' and not preview and (not scene['enabled'] or not scene['objects']):
        raise ValueError('实机运行需启用静态场景并填写现场障碍物')
    capture = observation(settings['observation_file'])
    settings.update(
        mode=mode, preview=preview, observation=capture,
        observation_q=capture['q'] if capture else servo['initial_joints'],
        calibration=calibration, tcp_camera=tcp_camera.tolist(), tcp_offset=offset.tolist(),
        scene=scene, attached=attached,
    )
    servo['tcp_offset'] = offset.tolist()
    servo['effector_type'] = settings['effector_type']
    servo['default_speed_scale'] = settings['speed_scale']
    control = dict(servo['control'])
    # The short local stroke uses the same controller at bounded approach speeds.
    control['linear_speed'] = min(control['linear_speed'], .06)
    control['angular_speed'] = min(control['angular_speed'], float(np.deg2rad(30.)))
    return settings, servo, control
