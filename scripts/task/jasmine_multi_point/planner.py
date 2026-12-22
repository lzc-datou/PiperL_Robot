"""MoveIt model and planning stack. Never launch a driver here."""

from pathlib import Path
from xml.etree import ElementTree
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from scripts.piperl.robot_model import configure_robot_description


def planning(initial, mode):
    if mode not in ('sim', 'preview', 'execute'):
        raise ValueError(mode)
    builder = configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l',
        effector_type='d405_connector',
        real_model=True,
        tcp_offset=[0.0] * 6,
        initial_positions_file=initial,
    )
    cfg = (
        builder.robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .trajectory_execution(file_path='config/moveit_controllers_none.yaml')
        .to_moveit_configs()
    )
    model = ElementTree.fromstring(cfg.robot_description['robot_description'])
    if [p.text for p in model.findall('ros2_control/hardware/plugin')] != ['mock_components/GenericSystem']:
        raise ValueError('mock_components required')
    # Keep controller callbacks loaded until rclcpp has destroyed its callback groups.
    manager = (
        Path(get_package_prefix('moveit_simple_controller_manager'))
        / 'lib/libmoveit_simple_controller_manager.so'
    )

    feedback = [] if mode == 'sim' else [('joint_states', '/feedback/joint_states')]
    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[cfg.robot_description],
            remappings=feedback,
        )
    ]
    if mode != 'preview':
        nodes.extend(
            [
                Node(
                    package='controller_manager',
                    executable='ros2_control_node',
                    parameters=[str(cfg.package_path / 'config/ros2_controllers.yaml')],
                    remappings=[] if mode == 'sim' else [('joint_states', '/control/joint_states')],
                ),
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=['joint_state_broadcaster', 'arm_controller'],
                ),
            ]
        )
    nodes.append(
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[cfg.to_dict(), {'allow_trajectory_execution': mode != 'preview'}],
            remappings=feedback,
            additional_env={'LD_PRELOAD': str(manager)},
        )
    )
    return LaunchDescription(nodes)
