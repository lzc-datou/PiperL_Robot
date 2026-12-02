"""Rebase the PiPER-L J6 zero in the simulation's shared robot description."""

from math import hypot, isfinite, radians
from pathlib import Path
from xml.etree import ElementTree as ET
import yaml
from scripts.piperl.robot_model import model_hash


SIMULATION_CONFIG = Path(__file__).resolve().parents[2] / 'config/simulation.yaml'


def simulation_joint6_offset(arm_type):
    profiles = yaml.safe_load(SIMULATION_CONFIG.read_text(encoding='utf-8'))
    degrees = profiles.get(arm_type, {}).get('joint6_zero_offset_deg', 0.)
    if isinstance(degrees, bool) or not isinstance(degrees, (int, float)) or not isfinite(degrees):
        raise ValueError(f'joint6_zero_offset_deg must be a finite angle in {SIMULATION_CONFIG}')
    return radians(degrees)


def simulated_joints(joints, offset):
    """Represent an existing nominal joint pose in the calibrated simulation."""
    positions = list(joints)
    positions[5] -= offset
    return positions


def rebase_joint6(joint, offset):
    from scipy.spatial.transform import Rotation

    limit = joint.find('limit')
    lower = float(limit.get('lower')) - offset
    upper = float(limit.get('upper')) - offset
    if not lower <= 0 <= upper:
        raise ValueError('The proposed J6 zero is outside the nominal J6 travel')

    origin = joint.find('origin')
    original = Rotation.from_euler('xyz', [float(value) for value in origin.get('rpy').split()])
    axis = [float(value) for value in joint.find('axis').get('xyz').split()]
    shift = Rotation.from_rotvec([value * offset / hypot(*axis) for value in axis])
    origin.set('rpy', ' '.join(map(str, (original * shift).as_euler('xyz'))))
    limit.set('lower', str(lower))
    limit.set('upper', str(upper))
    return lower, upper


def apply_simulation_zero(moveit, offset):
    if not offset:
        return
    description = moveit.robot_description
    model = ET.fromstring(description['robot_description'])
    joint = model.find("joint[@name='joint6']")
    lower, upper = rebase_joint6(joint, offset)
    initial = model.find("ros2_control/joint[@name='joint6']/state_interface[@name='position']/param[@name='initial_value']")
    if initial is not None and not lower <= float(initial.text) <= upper:
        raise ValueError('The simulated J6 initial position is outside the rebased J6 travel')
    moveit.planning_scene_monitor.update(
        piperl_simulation_joint6_offset=offset,
        piperl_nominal_model_sha256=model_hash(
            description['robot_description'], moveit.robot_description_semantic['robot_description_semantic'],
        ),
    )
    planning_limits = moveit.joint_limits.get('robot_description_planning', {}).get('joint_limits', {})
    wrist_limits = planning_limits.get('joint6', {})
    for key in ('min_position', 'max_position'):
        if key in wrist_limits:
            wrist_limits[key] -= offset
    description['robot_description'] = ET.tostring(model, encoding='unicode')
