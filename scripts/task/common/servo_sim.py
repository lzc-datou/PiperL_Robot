"""Offline D405 fixture and independent per-command validation. No driver."""
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from moveit.core.planning_scene import PlanningScene
from moveit.core.robot_model import RobotModel
from moveit.core.robot_state import RobotState
import numpy as np
from moveit_configs_utils import MoveItConfigsBuilder

from scripts.piperl.robot_model import configure_robot_description
from .servo.clearance import SELF_THRESHOLD, BUFFER
from .servo.executor import HZ
from .servo.geometry import matrix, pose7
from .servo.task_priority import tool_roll


def configure_ideal(config):
    config.update(rate=HZ, joint_acceleration=12.)
    config['control'].update(joint_command_mode='movej_tracking', mit_kp=None, mit_kd=None,
                             tracking_response_s=0., joint_jerk_limit=180.)


def robot_description(tcp):
    return configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l', effector_type='d405_connector', real_model=True,
        tcp_offset=tcp, effector_collisions=True).to_moveit_configs()


def wrist_radii(urdf):
    """Bound the distance of every connector collision point to each wrist axis."""
    root = ElementTree.fromstring(urdf)
    link = 'terminal_connector_link'

    def offset(node):
        origin = node.find('origin')
        return 0. if origin is None else np.linalg.norm(
            np.array(origin.get('xyz', '0 0 0').split(), dtype=float))

    radius = 0.
    for collision in root.findall(f"link[@name='{link}']/collision"):
        shape = collision.find('geometry')[0]
        if shape.tag == 'box':
            extent = .5*np.linalg.norm(np.array(shape.get('size').split(), dtype=float))
        elif shape.tag == 'cylinder':
            extent = np.hypot(float(shape.get('radius')), .5*float(shape.get('length')))
        else:
            return None
        radius = max(radius, offset(collision)+extent)
    if not radius:
        return None
    parents = {j.find('child').get('link'): j for j in root.findall('joint')}
    radii = []
    while link != 'link3':
        joint = parents[link]
        if joint.get('type') != 'fixed':
            if joint.get('type') != 'revolute' or joint.get('name') != f'joint{6-len(radii)}':
                return None
            radii.append(radius)
        radius += offset(joint)
        link = joint.find('parent').get('link')
    return np.array(radii[::-1]) if len(radii) == 3 else None


class Inspector:
    """Independent FK and self-collision using the same URDF/SRDF as the solver."""

    def __init__(self, robot, output, *, audit=False):
        with TemporaryDirectory(dir=output) as folder:
            urdf, srdf = Path(folder)/'arm.urdf', Path(folder)/'arm.srdf'
            urdf.write_text(robot.robot_description['robot_description'])
            srdf.write_text(robot.robot_description_semantic['robot_description_semantic'])
            self.model = RobotModel(str(urdf), str(srdf))
        self.scene = PlanningScene(self.model)
        self.state = RobotState(self.model)
        self.radii = wrist_radii(robot.robot_description['robot_description'])
        self.audit = [] if audit else None
        self.min_clearance = np.inf
        self.max_roll = 0.

    def clearance(self, probe, q):
        # J1..3 move both links rigidly. Each wrist rotation displaces any
        # connector point by at most its arc length. Use an exact FCL anchor,
        # never the QP's linearized distance, to certify this individual pose.
        if self.radii is not None and probe.anchor is not None:
            lower = probe.distance - self.radii @ abs(q[3:]-probe.anchor) - 1e-8
            if lower >= SELF_THRESHOLD+BUFFER:
                if self.audit is not None and lower < self.min_clearance:
                    self.audit.append((lower, q.copy()))
                return
        distance, _ = probe.exact(q)
        if not np.isfinite(distance) or distance < SELF_THRESHOLD+BUFFER:
            raise ValueError(f'连接件间隙 {distance*1000:.2f} mm，要求至少 {(SELF_THRESHOLD+BUFFER)*1000:g} mm')
        self.min_clearance = min(self.min_clearance, distance)

    def audit_minimum(self, probe):
        """Recover the exact minimum after the trial, including preview poses."""
        for lower, q in sorted(self.audit, key=lambda item: item[0]):
            if lower >= self.min_clearance:
                break
            distance, _ = probe.exact(q)
            if not np.isfinite(distance) or distance < lower:
                raise ValueError('连接件距离下界校验失败')
            self.min_clearance = min(self.min_clearance, distance)
        self.audit.clear()

    def record_roll(self, reference, actual):
        self.max_roll = max(self.max_roll, abs(tool_roll(reference, actual)))

    def check(self, servo, q, base, *, stage='执行位姿'):
        self.state.set_joint_group_positions('arm', q)
        self.state.update()
        if self.scene.is_state_colliding(self.state, 'arm', False):
            raise ValueError(f'{stage} MoveIt 自碰撞')
        tcp = self.state.get_global_link_transform('tcp_link').copy()
        actual = servo.model.pose(q)
        if not np.max(abs(tcp-matrix(actual))) <= 1e-8:
            raise ValueError('MoveIt 和控制器 FK 不一致')
        self.clearance(servo.probe, q)
        if servo.bounds is not None:
            low, high = servo.bounds
            if np.any(tcp[:3, 3] < low) or np.any(tcp[:3, 3] > high):
                raise ValueError(f'{stage}工作空间越界，TCP {tcp[:3, 3]*1000} mm')
        self.record_roll(base if base.shape == (7,) else pose7(base), actual)
        return tcp
