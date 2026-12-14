"""PiPER-L fixed effector selection for the project launchers."""

import hashlib

D405_CONNECTOR = 'd405_connector'
PASSIVE_EFFECTORS = ('none', D405_CONNECTOR)
D405_COLLISION_LINKS = (
    'terminal_connector_link', 'terminal_mounting_plate_link',
    'terminal_camera_plate_link', 'd405_housing_link',
)


def d405_front_tcp():
    """Front aperture centre in driver link6 axes, using the same mount as Xacro."""
    import math
    from pathlib import Path
    import yaml

    mount = yaml.safe_load((Path(__file__).resolve().parents[2]/'config/terminal_connector/mount.yaml').read_text())
    yaw = math.radians(mount['flange_yaw_deg']+mount['real_joint6_zero_offset_deg'])
    # connector.stl front rim centre (0, 82, -60) mm after Rx(pi/2), then Rz(yaw).
    return [round(-.060*math.sin(yaw), 12), round(.060*math.cos(yaw), 12), .082, 0., 0., 0.]


def driver_effector_type(arm_type, effector_type):
    if effector_type == D405_CONNECTOR:
        if arm_type != 'piper_l':
            raise ValueError('d405_connector requires arm_type:=piper_l')
        return 'none'
    return effector_type


def configure_robot_description(builder, *, arm_type, effector_type, tcp_offset, real_model,
                                initial_positions_file=None, effector_collisions=True):
    """Use the same fixed effector selection for the URDF and SRDF."""
    mappings = {
        'arm_type': arm_type,
        'effector_type': driver_effector_type(arm_type, effector_type),
        'mount_d405_connector': str(effector_type == D405_CONNECTOR).lower(),
        'terminal_connector_collision': str(effector_collisions).lower(),
    }
    urdf = dict(mappings, d405_real_mount=str(real_model).lower(),
                tcp_offset_xyz=' '.join(map(str, tcp_offset[:3])),
                tcp_offset_rpy=' '.join(map(str, tcp_offset[3:])))
    if initial_positions_file is not None:
        urdf['initial_positions_file'] = str(initial_positions_file)
    return (
        builder.robot_description(file_path='config/agx_arm.urdf.xacro', mappings=urdf)
        .robot_description_semantic(file_path='config/agx_arm.srdf.xacro', mappings=mappings)
    )


def has_d405_collisions(urdf):
    return all(urdf.find(f"link[@name='{link}']/collision") is not None
               for link in D405_COLLISION_LINKS)


def model_hash(urdf, srdf):
    return hashlib.sha256((urdf + '\n' + srdf).encode()).hexdigest()


def check_planning_effector(urdf, effector_type):
    if effector_type == D405_CONNECTOR and not has_d405_collisions(urdf):
        raise RuntimeError('当前 MoveIt 模型缺少 d405_connector 碰撞体，请重新启动对应的规划配置')
    if effector_type == 'none':
        attachments = urdf.findall("joint/parent[@link='link6']/../child")
        if any(child.get('link') != 'tcp_link' for child in attachments):
            raise RuntimeError('任务要求裸法兰，请使用 effector_type:=none 的 MoveIt 模型')
