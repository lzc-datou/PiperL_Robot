"""Resolve live calibration explicitly. No ROS initialisation or driver calls here."""

import json
import os
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from scripts.piperl.robot_model import d405_front_tcp, has_d405_collisions
from scripts.task.common.schema import load_scene
from scripts.task.servo_tracking.core import RobotModel, load_config
from scripts.task.visual_servo.geometry import calibration, tcp_transform
from scripts.tools.tcp_calibration.session import profile_from_file
from scripts.tools.tcp_calibration.solver import moveit_offset

from ..paths import CONFIG, ROOT

SIM_CAMERA = '/jasmine_fixture/synthetic_d405'
PROFILE = ROOT / 'scripts/task/visual_servo/config/local_rgbd.xml'


def transport(mode):
    domain = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
    if mode not in ('real', 'sim', 'observe') or mode != 'sim' and 90 <= domain <= 99:
        raise ValueError('实机和只读观测不得混用隔离仿真域')
    if mode == 'sim' and not 90 <= domain <= 99:
        raise ValueError('仿真只使用隔离域 90–99')
    if (
        not 0 <= domain <= 232
        or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'SYSTEM_DEFAULT'
        or os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') != str(PROFILE)
        or os.environ.get('ROS_DISCOVERY_SERVER')
        or os.environ.get('ROS_STATIC_PEERS')
    ):
        raise ValueError('需要从 run.sh 启动本机独占的共享内存通信')
    root = ET.parse(PROFILE)
    if root.findtext('.//{*}useBuiltinTransports') != 'false' or [
        n.text for n in root.findall('.//{*}transport_descriptor/{*}type')
    ] != ['SHM']:
        raise ValueError('DDS 通信配置已变化')


def calibration_info(cfg, directory, tcp_file, verified_cad):
    cad = d405_front_tcp()
    if tcp_file:
        path = Path(tcp_file).expanduser().resolve(strict=True)
        offset = list(map(float, moveit_offset(profile_from_file(path))))
        source = dict(kind='profile', path=str(path), sha256=sha256(path.read_bytes()).hexdigest())
    else:
        offset = cad
        source = dict(kind='site_checked_cad' if verified_cad else 'nominal_cad')
    actual = tcp_transform(offset)
    nominal = tcp_transform(cad)
    source.update(
        delta_m=(actual[:3, 3] - nominal[:3, 3]).tolist(),
        angle_rad=float(Rotation.from_matrix(nominal[:3, :3].T @ actual[:3, :3]).magnitude()),
    )
    matrix, _, meta = calibration(dict(frame=cfg['camera_frame']), directory, work_offset=offset)
    session = (Path(meta['directory']) / 'session.json').read_bytes()
    info = json.loads(session)
    meta.update(
        session_sha256=sha256(session).hexdigest(),
        serial=info.get('camera_serial') or '',
        assumed_zero_tcp='tcp_offset' not in info,
    )
    return offset, source, matrix.tolist(), meta


def limits():
    cfg = yaml.safe_load((CONFIG / 'limits.yaml').read_bytes())
    if not (
        0 < cfg['max_age_s'] <= 0.23
        and 0 < cfg['max_feedback_gap_s'] <= 0.05
        and 0 < cfg['max_sample_gap_s'] <= 0.18
        and 0 < cfg['rgbd_slop_s'] <= 0.012
        and cfg['depth_scale_m'] == 0.001
        and 0 < cfg['path_tolerance_m'] <= 0.00045
        and 0 < cfg['path_angle_deg'] <= 0.35
    ):
        raise ValueError('D405 曝光、反馈或筒口校验参数超限')
    return cfg


def prepare(
    mode,
    *,
    handeye_dir=None,
    tcp_file=None,
    verified_cad=False,
    serial='',
    site_checked=False,
    scene_path=CONFIG / 'scene.yaml'
):
    """Pin the calibration and scene without starting a camera or a controller."""
    if mode not in ('observe', 'real', 'sim'):
        raise ValueError('未知相机模式')
    cfg = limits()
    if mode == 'sim':
        if serial or handeye_dir or tcp_file or site_checked or verified_cad:
            raise ValueError('隔离仿真不能混用实机参数')
        cfg['camera_topic'] = SIM_CAMERA
        serial = 'fixture'
        handeye_dir = yaml.safe_load((CONFIG / 'camera.yaml').read_bytes())['session']
    elif not handeye_dir:
        raise ValueError('请指定手眼会话')
    if mode == 'real' and not (site_checked is True and serial and bool(tcp_file) != bool(verified_cad)):
        raise ValueError('实机需要复核现场、相机序列号与工作 TCP')
    tcp, work, tc, meta = calibration_info(cfg, handeye_dir, tcp_file, verified_cad)
    if mode == 'real':
        # The CAD collision model must match the selected mouth.
        if np.linalg.norm(work['delta_m']) > cfg['path_tolerance_m'] or work['angle_rad'] > np.deg2rad(
            cfg['path_angle_deg']
        ):
            raise ValueError('所选 TCP 与孔口模型差异超出路径余量，请核对装配和工具模型')
        if not serial.isdecimal() or (meta['serial'] and serial != meta['serial']):
            raise ValueError('实机需要对应 D405 的数字序列号')

    # Keep the existing control-mode preflight. Motion uses the official multi-point stack.
    control = load_config(ROOT / 'scripts/task/servo_tracking/config/config.yaml')['control']
    if control['joint_command_mode'] == 'mit_tracking' or control['joint_jerk_limit'] is not None:
        raise ValueError('只使用官方位置执行链')
    scene = load_scene(scene_path, 'base_link')
    if not scene['enabled'] or not any(
        o['id'] == 'tabletop' and o['shape'] == 'box' for o in scene['objects']
    ):
        raise ValueError('必须保留桌面碰撞体')
    return dict(
        mode=mode,
        tcp_camera=tc,
        tcp_offset=tcp,
        work_tcp=work,
        handeye=meta,
        camera_serial=serial,
        site_checked=site_checked,
        limits=cfg,
        scene=scene,
    )


def real_settings(initial, serial, tcp_file, scene_path=CONFIG / 'scene.yaml'):
    """Pin the calibration and actual device the operator just checked."""
    settings = prepare(
        'real',
        scene_path=scene_path,
        handeye_dir=initial['handeye']['directory'],
        tcp_file=tcp_file,
        verified_cad=tcp_file is None,
        serial=serial,
        site_checked=True,
    )
    if (
        initial.get('camera_serial')
        and initial['camera_serial'] != serial
        or any(settings[k] != initial[k] for k in ('handeye', 'tcp_camera', 'tcp_offset', 'limits', 'scene'))
        or initial['work_tcp'].get('sha256') != settings['work_tcp'].get('sha256')
    ):
        raise ValueError('确认期间相机、标定或场景已变化，取消本次授权')
    return settings


def verify_mount(description, model, tcp):
    if not has_d405_collisions(ET.fromstring(description)):
        raise ValueError('末端碰撞体不全')
    q = np.array([[0.0, 1.3, -1.5, 0.1, 0.8, a] for a in (-0.2, 0, 0.2)])
    flange = RobotModel(description, tip='link6').transforms(q)
    mount = RobotModel(description, tip='terminal_connector_link').transforms(q)
    if not (
        np.allclose(model.transforms(q), flange @ tcp_transform(tcp), atol=1e-8)
        and np.allclose(
            (mount @ [0.0, 0.082, -0.06, 1.0])[:, :3],
            (flange @ tcp_transform(d405_front_tcp()))[:, :3, 3],
            atol=1e-8,
        )
        and np.allclose(mount[:, :3, 1], flange[:, :3, 2], atol=1e-8)
    ):
        raise ValueError('运行时 J6、安装角、工作 TCP 和筒口不一致')


def model_for_observation(settings):
    """Generate the same kinematics without launching ROS controllers or opening CAN."""
    from moveit_configs_utils import MoveItConfigsBuilder

    from scripts.piperl.robot_model import configure_robot_description

    builder = configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l',
        effector_type='d405_connector',
        tcp_offset=settings['tcp_offset'],
        real_model=True,
    )
    urdf = builder.to_moveit_configs().robot_description['robot_description']
    model = RobotModel(urdf)
    verify_mount(urdf, model, settings['tcp_offset'])
    return model, urdf
