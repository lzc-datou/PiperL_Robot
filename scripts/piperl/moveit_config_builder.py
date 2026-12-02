"""Extend the official MoveIt launchers with the fixed PiPER-L effector."""

from ast import literal_eval
from pathlib import Path
import sys

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from _upstream_moveit_config_builder import (
    ALL_ARM_TYPES,
    ALL_EFFECTOR_TYPES as UPSTREAM_EFFECTORS,
    ALL_REVO2_TYPES,
    build_moveit_config as build_upstream_config,
    declare_common_args as declare_upstream_args,
)

root = str(Path(__file__).resolve().parents[2])
if root not in sys.path:
    sys.path.insert(0, root)
from scripts.piperl.robot_model import D405_CONNECTOR, configure_robot_description
from scripts.piperl.simulation_zero import apply_simulation_zero, simulation_joint6_offset

ALL_EFFECTOR_TYPES = [*UPSTREAM_EFFECTORS, D405_CONNECTOR]


def declare_common_args():
    effector = DeclareLaunchArgument('effector_type', default_value='none',
                                     choices=ALL_EFFECTOR_TYPES, description='Effector type.')
    return [effector if argument.name == 'effector_type' else argument
            for argument in declare_upstream_args()]


def build_moveit_config(context):
    arm_type = LaunchConfiguration('arm_type').perform(context)
    real_effector = LaunchConfiguration('piperl_real_effector_type', default='').perform(context)
    effector_type = real_effector or LaunchConfiguration('effector_type').perform(context)
    # The combined official launch declares a CAN port even when follow is false.
    has_driver = real_effector or 'can_port' in context.launch_configurations
    simulation = not has_driver and LaunchConfiguration('follow').perform(context) == 'false'
    if effector_type == D405_CONNECTOR:
        tcp_offset = literal_eval(LaunchConfiguration('tcp_offset').perform(context))
        description = configure_robot_description(
            MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
            arm_type=arm_type, effector_type=effector_type, tcp_offset=tcp_offset,
            real_model=not simulation,
        )
        moveit = (description.robot_description_kinematics(file_path='config/kinematics.yaml')
                  .joint_limits(file_path='config/joint_limits.yaml')
                  .sensors_3d(file_path='config/sensors_3d.yaml')
                  .trajectory_execution(file_path='config/moveit_controllers_none.yaml')
                  .to_moveit_configs())
    else:
        moveit = build_upstream_config(context)

    if simulation:
        apply_simulation_zero(moveit, simulation_joint6_offset(arm_type))
    return moveit
