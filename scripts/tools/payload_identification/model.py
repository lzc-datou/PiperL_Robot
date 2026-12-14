"""Gravity in the driver link6 frame. No ROS, SDK initialization or CAN interface."""

from functools import lru_cache
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
URDF = ROOT / (
    'piperl_ws/src/agx_arm_ros/src/agx_arm_description/'
    'agx_arm_urdf/piper_l/urdf/piper_l_description.urdf'
)
SDK = ROOT / 'external/pyAgxArm/pyAgxArm/api/constants.py'
DOWN = (0.0, 0.0, -1.0)


def vector(x, n):
    a = np.asarray(x, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f'需要 {n} 个有限数')
    return a


def gravity(down):
    a = vector(down, 3)
    length = np.linalg.norm(a)
    if not np.isfinite(length) or length < 1e-9:
        raise ValueError('基座系重力方向无效')
    return a * (9.81 / length)


@lru_cache(maxsize=1)
def current_scales():
    # Read the pinned project's model-specific K, B and C. Never create a driver.
    constants = runpy.run_path(str(SDK))
    values = np.prod(
        [vector(constants['ROBOT_JOINT_TORQUE_' + key]['piper_l'], 6) for key in 'KBC'], axis=0
    )
    if not np.isfinite(values).all() or np.any(values <= 0):
        raise ValueError('PiPER-L 力矩系数无效')
    values.setflags(write=False)
    return values


def _xyz(tag, attr='xyz'):
    return vector(tag.attrib[attr].split(), 3)


@lru_cache(maxsize=1)
def chain():
    robot = ET.parse(URDF)
    links = []
    parent = 'base_link'
    for i in range(1, 7):
        joint = robot.find(f"./joint[@name='joint{i}']")
        if joint.find('parent').get('link') != parent or joint.get('type') != 'revolute':
            raise ValueError('需要 PiPER-L 六轴串联 URDF')
        parent = joint.find('child').get('link')
        body = robot.find(f"./link[@name='{parent}']/inertial")
        origin = joint.find('origin')
        axis = _xyz(joint.find('axis'))
        mass = float(body.find('mass').get('value'))
        if not np.isclose(np.linalg.norm(axis), 1.0) or not (0 < mass < np.inf):
            raise ValueError('URDF 关节轴或连杆质量无效')
        links.append(
            (
                _xyz(origin),
                Rotation.from_euler('xyz', _xyz(origin, 'rpy')).as_matrix(),
                axis,
                mass,
                _xyz(body.find('origin')),
            )
        )
    if parent != 'link6':
        raise ValueError('末端不是 link6')
    return links


def geometry(q):
    """Return joint axes, origins, mass points, flange position and rotation in base."""
    p, R = np.zeros(3), np.eye(3)
    axes, origins, bodies = [], [], []
    for angle, (xyz, rpy, axis, mass, center) in zip(vector(q, 6), chain()):
        p = p + R @ xyz
        R = R @ rpy
        origins.append(p)
        axes.append(R @ axis)
        R = R @ Rotation.from_rotvec(axis * angle).as_matrix()
        bodies.append((mass, p + R @ center))
    return np.asarray(axes), np.asarray(origins), bodies, p, R


def regressor(q, down=DOWN):
    """tau_hold = bare + Y @ [mass, mass*cx, mass*cy, mass*cz] in SI units."""
    axes, origins, links, flange, rotation = geometry(q)
    g = gravity(down)
    # -axis dot ((point - joint_origin) cross g) per kg.
    arms = np.cross(axes, g)
    bare = np.zeros(6)
    for j, (mass, center) in enumerate(links, start=1):
        bare[:j] += mass * np.sum(arms[:j] * (center - origins[:j]), axis=1)
    Y = np.column_stack((np.sum(arms * (flange - origins), axis=1), arms @ rotation))
    return bare, Y


@lru_cache(maxsize=1)
def joint_limits():
    robot = ET.parse(URDF)
    limits = [robot.find(f"./joint[@name='joint{i}']/limit") for i in range(1, 7)]
    return tuple(vector([node.get(key) for node in limits], 6) for key in ('lower', 'upper'))
