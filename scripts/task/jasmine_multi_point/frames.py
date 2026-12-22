"""Attach the camera's existing optical tree using the calibrated colour transform."""

from copy import deepcopy
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import StaticTransformBroadcaster
from scripts.task.common.planning_scene import fingerprint
from scripts.task.common.schema import JOINTS
from scripts.task.servo_tracking.core import RobotModel
from scripts.task.visual_servo.geometry import matrix, tcp_transform
from scripts.tools.handeye_calibration.quality import checked_transform


def message(node, parent, child, t):
    msg = TransformStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    v = msg.transform.translation
    v.x, v.y, v.z = t[:3, 3].tolist()
    q = msg.transform.rotation
    q.x, q.y, q.z, q.w = Rotation.from_matrix(t[:3, :3]).as_quat().tolist()
    return msg


def lookup(c, parent, child):
    t = c.scene.transforms.lookup_transform(parent, child, Time(), timeout=Duration(seconds=4)).transform
    q = t.rotation
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    m[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return m


def mount_transform(link_T_work, work_T_color, root_T_color):
    return checked_transform(link_T_work @ work_T_color @ np.linalg.inv(root_T_color))


def attach(c, settings, log):
    color = settings['limits']['camera_frame']
    root = color.removesuffix('_color_optical_frame') + '_link'
    root_T_color = lookup(c, root, color)
    work_T_color = checked_transform(settings['tcp_camera'])
    link_T_work = tcp_transform(settings['tcp_offset'])
    link_T_root = mount_transform(link_T_work, work_T_color, root_T_color)
    frames = yaml.safe_load(c.scene.transforms.all_frames_as_yaml()) or {}
    parent = frames.get(root, {}).get('parent')
    if parent and parent != 'link6':
        raise RuntimeError(f'{root} 已有父坐标系 {parent}，禁止重复挂接')
    if not parent:
        c.mount_tf = StaticTransformBroadcaster(c.node)
        c.mount_tf.sendTransform(message(c.node, 'link6', root, link_T_root))
    actual = lookup(c, 'link6', color)
    if not np.allclose(actual, link_T_work @ work_T_color, atol=1e-6, rtol=0):
        raise RuntimeError('D405 TF 与手眼标定不一致')
    log.write(
        'mount_tf.json',
        dict(
            root=root,
            color=color,
            link6_T_root=link_T_root.tolist(),
            link6_T_color=actual.tolist(),
            existing=bool(parent),
        ),
    )


class WristScene:
    """Compare calibrated wrist frames in link6, retaining the full obstacle check."""

    def __init__(self, model, world_T_base, mounts):
        self.model = model
        self.world_T_base = world_T_base
        self.mounts = mounts

    def __call__(self, scene):
        joints = scene.robot_state.joint_state
        if (
            joints.header.frame_id != 'world'
            or len(joints.name) != len(joints.position)
            or len(set(joints.name)) != len(joints.name)
            or not set(JOINTS).issubset(joints.name)
        ):
            raise RuntimeError('规划场景缺少可核验的关节快照')
        q = np.array([joints.position[joints.name.index(name)] for name in JOINTS])
        if not np.isfinite(q).all():
            raise RuntimeError('规划场景关节快照无效')
        world_T_link = self.world_T_base @ self.model.transforms(q)[0]
        # MoveIt stores world_T_frame under header=frame, child=world.
        # Use joints from this same snapshot, never newer live feedback.
        normalized = deepcopy(scene)
        seen = set()
        for tf in normalized.fixed_frame_transforms:
            name = tf.header.frame_id
            if name not in self.mounts:
                continue
            if name in seen or tf.child_frame_id != 'world':
                raise RuntimeError(f'规划场景相机 TF 重复或方向异常: {name}')
            seen.add(name)
            t, r = tf.transform.translation, tf.transform.rotation
            measured = matrix([t.x, t.y, t.z, r.x, r.y, r.z, r.w])
            mount = self.mounts[name]
            if not np.allclose(measured, world_T_link @ mount, atol=1e-6, rtol=0):
                raise RuntimeError(f'规划场景相机 TF 与关节快照及手腕安装不符: {name}')
            t.x, t.y, t.z = mount[:3, 3].tolist()
            r.x, r.y, r.z, r.w = Rotation.from_matrix(mount[:3, :3]).as_quat().tolist()
        if seen != set(self.mounts):
            raise RuntimeError(f'规划场景相机 TF 缺失: {sorted(set(self.mounts)-seen)}')
        return fingerprint(normalized)


def verify_tree(c, settings, log):
    color = settings['limits']['camera_frame']
    world_T_color = lookup(c, 'world', color)
    base_T_color = lookup(c, 'base_link', color)
    prefix = color.removesuffix('_color_optical_frame')
    names = [
        prefix + '_link',
        color,
        prefix + '_color_frame',
        prefix + '_depth_frame',
        prefix + '_depth_optical_frame',
    ]
    mounts = {name: lookup(c, 'link6', name) for name in names}
    calibrated = tcp_transform(settings['tcp_offset']) @ checked_transform(settings['tcp_camera'])
    if not np.allclose(mounts[color], calibrated, atol=1e-6, rtol=0):
        raise RuntimeError('规划前相机 TF 与手眼标定不符')
    c.scene_fingerprint = WristScene(RobotModel(c.urdf, tip='link6'), lookup(c, 'world', 'base_link'), mounts)
    log.write(
        'camera_tf.json',
        dict(
            world_T_color=world_T_color.tolist(),
            base_T_color=base_T_color.tolist(),
            link6_T_frames={k: v.tolist() for k, v in mounts.items()},
        ),
    )


def simulated_camera(c, settings, log):
    """Provide the RealSense root-to-optical branch in the isolated mock domain."""
    color = settings['limits']['camera_frame']
    prefix = color.removesuffix('_color_optical_frame')
    root = prefix + '_link'
    optical = np.eye(4)
    optical[:3, :3] = Rotation.from_quat([-0.5, 0.5, -0.5, 0.5]).as_matrix()
    color_T_depth = checked_transform(settings['snapshot']['color_T_depth'])
    root_T_color_frame = optical @ np.linalg.inv(color_T_depth) @ np.linalg.inv(optical)
    c.camera_tf = StaticTransformBroadcaster(c.node)
    c.camera_tf.sendTransform(
        [
            message(c.node, root, prefix + '_depth_frame', np.eye(4)),
            message(c.node, prefix + '_depth_frame', prefix + '_depth_optical_frame', optical),
            message(c.node, root, prefix + '_color_frame', root_T_color_frame),
            message(c.node, prefix + '_color_frame', color, optical),
        ]
    )
    attach(c, settings, log)
    verify_tree(c, settings, log)
