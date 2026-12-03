"""Private task stack: sim never creates an SDK/CAN driver."""
from pathlib import Path
from xml.etree import ElementTree as ET
import tempfile
import os
import shutil
import sys
ROOT_ENV = os.environ.get('PIPERL_ROOT')
if ROOT_ENV and ROOT_ENV not in sys.path: sys.path.insert(0, ROOT_ENV)
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent, TimerAction, LogInfo, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from servo_tracking.core import JOINTS, SERVO_MAX_EXPECTED_LATENCY_S, load_config, joint_speed_limits
from scripts.piperl.robot_model import (
    PASSIVE_EFFECTORS, configure_robot_description, driver_effector_type, has_d405_collisions,
)
from scripts.piperl.simulation_zero import apply_simulation_zero, simulated_joints, simulation_joint6_offset
from scripts.tools.gamepad_control.settings import load_tool_config
from scripts.tools.gamepad_control.tcp_profiles import TCP_PROFILES_PATH


def build(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('sim', 'real'):
        raise ValueError('mode must be sim or real')
    config_file = LaunchConfiguration('config').perform(context)
    control_file = LaunchConfiguration('control_config', default='').perform(context)
    config = load_config(config_file, control_file)
    gamepad_mode = LaunchConfiguration('gamepad', default='false').perform(context) == 'true'
    gamepad_config = LaunchConfiguration('gamepad_config', default='').perform(context)
    input_source = LaunchConfiguration('gamepad_input_source', default='fixture').perform(context)
    input_device = LaunchConfiguration('gamepad_device', default='').perform(context)
    gamepad_link_verified = LaunchConfiguration('gamepad_link_verified', default='false').perform(context) == 'true'
    gamepad_mapping_verified = LaunchConfiguration('gamepad_mapping_verified', default='false').perform(context) == 'true'
    vision = LaunchConfiguration('visual_config', default='').perform(context)
    visit = LaunchConfiguration('visit_config', default='').perform(context)
    if visit and (vision or gamepad_mode):
        raise ValueError('四板访问需要独占执行栈')
    if visit:
        visit_settings = yaml.safe_load(Path(visit).read_text(encoding='utf-8'))
        if visit_settings['mode'] != mode or visit_settings['tcp_offset'] != config['tcp_offset']:
            raise ValueError('四板访问的执行模式或工作 TCP 与启动配置不一致')
    vision_params = {}
    if vision:
        import numpy as np
        from scripts.task.visual_servo.aruco import aruco_settings
        from scripts.task.visual_servo.geometry import settings, calibration
        if gamepad_mode:
            raise ValueError('视觉跟踪与手柄不能同时占用执行栈')
        visual = settings(vision)
        aruco = aruco_settings(visual, sim=mode == 'sim')
        directory = LaunchConfiguration('handeye_dir', default='').perform(context)
        calibration(visual, directory, mode == 'sim')
        if np.any(config['tcp_offset']):
            raise ValueError('视觉任务要求与标定一致的零 TCP 偏移')
        logs = Path(LaunchConfiguration('visual_log_dir').perform(context)).resolve()
        logs.mkdir(parents=True, exist_ok=True)
        control = dict(config['control'])
        control['linear_speed'] = min(control['linear_speed'], visual['linear_speed_mps'])
        control['angular_speed'] = min(control['angular_speed'], float(np.deg2rad(visual['angular_speed_deg_s'])))
        for key, limit in (('linear_acceleration', visual['linear_acceleration_mps2']),
                           ('angular_acceleration', float(np.deg2rad(visual['angular_acceleration_deg_s2'])))):
            control[key] = limit if control[key] is None else min(control[key], limit)
        control_path = logs/'control.yaml'
        control_path.write_text(yaml.safe_dump(control))
        config = load_config(config_file, control_path)
        vision_params = dict(visual_config=vision, visual_log_dir=str(logs), handeye_dir=directory)
    if gamepad_mode:
        if not gamepad_config:
            gamepad_config = str(Path(os.environ.get('PIPERL_ROOT',''))/'scripts/tools/gamepad_control/config/config.yaml')
        gp = load_tool_config(gamepad_config)
        if mode == 'real' and (input_source != 'evdev' or not gamepad_link_verified or not gamepad_mapping_verified):
            raise ValueError('实机模式只接受已分别验证失联行为与轴映射的 evdev 输入')
        if mode == 'real' and input_source == 'fixture':
            raise ValueError('实机模式禁止输入 fixture')
        if input_source == 'fixture' and mode != 'sim':
            raise ValueError('fixture 仅允许纯仿真')
        config['joint_speed'] = min(float(config['joint_speed']), float(gp['joint_speed']))
        config['joint_acceleration'] = min(float(config['joint_acceleration']), float(gp['joint_acceleration']))
        config['default_speed_scale'] = float(gp['default_speed_scale'])
    configured_effector = config.get('effector_type', 'none')
    mode_effector = configured_effector.get(mode, 'none') if isinstance(configured_effector, dict) else configured_effector
    effector_type = LaunchConfiguration('effector_type', default='').perform(context) or mode_effector
    if effector_type not in PASSIVE_EFFECTORS:
        raise ValueError('effector_type 必须为 none 或 d405_connector')
    coordinates = config.get('simulation_joint_coordinates', 'nominal')
    if coordinates not in ('nominal', 'calibrated'):
        raise ValueError('simulation_joint_coordinates 必须为 nominal 或 calibrated')
    joint6_offset = simulation_joint6_offset('piper_l') if mode == 'sim' else 0.
    rebase_positions = bool(joint6_offset) and coordinates == 'nominal'
    if rebase_positions:
        for key in ('initial_joints', 'ready_joints'):
            config[key] = simulated_joints(config[key], joint6_offset)
        config['simulation_joint_coordinates'] = 'calibrated'
    control_file = config['control_config']
    if config['control_legacy_overrides']:
        effective = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_control_', delete=False)
        yaml.safe_dump(config['control'], effective)
        effective.close()
        control_file = effective.name
    if gamepad_mode or rebase_positions or effector_type != configured_effector:
        config['control_config'] = control_file
        config['effector_type'] = effector_type
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_task_', delete=False) as effective:
            yaml.safe_dump(config, effective)
            config_file = effective.name
    initial = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_initial_', delete=False)
    yaml.safe_dump({'initial_positions': dict(zip(JOINTS, config['initial_joints']))}, initial)
    initial.close()
    tcp = config['tcp_offset']
    # The board visit task plans its approach trajectories. Other real sessions
    # in this stack use the arm's base collision model for continuous control.
    description = configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l', effector_type=effector_type, tcp_offset=tcp, real_model=mode == 'real',
        initial_positions_file=initial.name, effector_collisions=mode == 'sim' or bool(visit),
    )
    moveit = (description.robot_description_kinematics(file_path='config/kinematics.yaml')
              .joint_limits(file_path='config/joint_limits.yaml')
              .planning_pipelines(default_planning_pipeline='ompl',
                                  pipelines=['ompl'])
              .trajectory_execution(file_path='config/moveit_controllers_none.yaml')
              .to_moveit_configs())
    if visit and mode == 'real' and not visit_settings['preview'] and not visit_settings.get('attached'):
        model = ET.fromstring(moveit.robot_description['robot_description'])
        if not has_d405_collisions(model):
            raise ValueError('实机四板访问需加载末端连接件与 D405 的碰撞体，或在场景 attached 中配置实物')
    apply_simulation_zero(moveit, joint6_offset)
    for name, limit in zip(JOINTS, joint_speed_limits(config)):
        moveit.joint_limits['robot_description_planning']['joint_limits'][name].update(
            has_velocity_limits=True, max_velocity=float(limit),
            has_acceleration_limits=True, max_acceleration=float(config['joint_acceleration']))
    ns = '/piper_servo'
    feedback = ns + ('/feedback/joint_states' if mode == 'real' else '/commanded_joint_states')
    servo_feedback = ns+'/guard/servo_joint_states' if (vision or visit or gamepad_mode) and mode == 'real' else feedback
    remaps = [('/tf', ns+'/tf'), ('/tf_static', ns+'/tf_static'), ('joint_states', feedback)]
    model_parameters = [moveit.robot_description, moveit.robot_description_semantic,
                        moveit.robot_description_kinematics, moveit.joint_limits]
    nodes = []
    def node(package, executable, name, params, mappings=None, arguments=None):
        action = Node(package=package, executable=executable, name=name, namespace=ns,
                      parameters=params, remappings=remaps+(mappings or []), arguments=arguments or [], output='screen')
        nodes.append(action)
        return action
    # MoveGroup plans only; the watchdog owns the controller's action executor.
    node('moveit_ros_move_group', 'move_group', 'move_group', [moveit.to_dict(), {
        'allow_trajectory_execution': False, 'publish_robot_description_semantic': True,
        'publish_planning_scene': True, 'publish_geometry_updates': True,
        'publish_state_updates': True, 'publish_transforms_updates': True,
    }])
    node('robot_state_publisher', 'robot_state_publisher', 'robot_state_publisher', [moveit.robot_description])
    controller_file = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_controllers_', delete=False)
    yaml.safe_dump({
        ns+'/controller_manager': {'ros__parameters': {'update_rate': 200,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            'arm_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
        ns+'/arm_controller': {'ros__parameters': {'joints': JOINTS, 'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'], 'allow_nonzero_velocity_at_trajectory_end': True}},
    }, controller_file)
    controller_file.close()
    # This mock is a controller-side trajectory sampler, never the real feedback source.
    controller = Node(package='controller_manager', executable='ros2_control_node', name='controller_manager', namespace=ns,
        parameters=[moveit.robot_description, controller_file.name],
        remappings=[('joint_states', ns+'/commanded_joint_states'), ('robot_description', ns+'/robot_description')], output='screen')
    nodes.append(controller)
    spawners = [Node(package='controller_manager', executable='spawner', namespace=ns,
        arguments=[name, '-c', ns+'/controller_manager', '--controller-manager-timeout', '30'], output='screen')
        for name in ('joint_state_broadcaster', 'arm_controller')]
    servo = {
        'move_group_name': 'arm', 'publish_period': 1./config['rate'], 'max_expected_latency': SERVO_MAX_EXPECTED_LATENCY_S,
        'command_in_type': 'speed_units', 'scale': {'linear': config['linear_speed'], 'rotational': config['angular_speed'], 'joint': 1. if gamepad_mode else .3},
        'joint_command_in_topic': ns+'/servo_node/delta_joint_cmds',
        'command_out_type': 'trajectory_msgs/JointTrajectory', 'command_out_topic': ns+'/servo/trajectory',
        'joint_topic': servo_feedback, 'monitored_planning_scene_topic': ns+'/monitored_planning_scene',
        'is_primary_planning_scene_monitor': False, 'check_collisions': True, 'collision_check_rate': 30.,
        'self_collision_proximity_threshold': .01, 'scene_collision_proximity_threshold': .025,
        'joint_limit_margins': [config['joint_margin']], 'incoming_command_timeout': config['command_timeout'],
        # Keep the solved TCP direction through the last bound check. The
        # gamepad guard keeps the session open on JOINT_BOUND, so a fresh
        # inward request can retreat without unlocking or restarting.
        'halt_all_joints_in_joint_mode': True,
        # Native JOINT_JOG skips Cartesian condition-number scaling while the
        # shared official output path retains collisions and joint constraints.
        'publish_joint_positions': True, 'publish_joint_velocities': True,
        'use_smoothing': True, 'smoothing_filter_plugin_name': 'online_signal_smoothing::AccelerationLimitedPlugin',
        'apply_twist_commands_about_ee_frame': True,
    }
    node('moveit_servo', 'servo_node', 'servo_node', model_parameters + [
        {'moveit_servo': servo, 'update_period': 1./config['rate'], 'planning_group_name': 'arm'}])
    if gamepad_mode:
        guard_params = {'config_file': config_file, 'control_config_file': control_file, 'mode': mode,
                        'gamepad_mode': True, 'gamepad_input_timeout_s': gp['input_timeout_s'],
                        'gamepad_gui_timeout_s': gp['gui_timeout_s'],
                        'gamepad_deadzone': gp['deadzone'],
                        'gamepad_stop_settle_window_s': gp['stop_settle_window_s'],
                        'gamepad_stop_joint_span_rad': gp['stop_joint_span_rad'],
                        'require_verified_gamepad_link': True,
                        'require_verified_gamepad_mapping': True}
        node('piper_servo_tracking', 'servo_guard', 'servo_guard', [moveit.robot_description, guard_params])
        node('piper_servo_tracking', 'gamepad_backend', 'gamepad_backend', [moveit.robot_description, {
            'config_file': config_file, 'mode': mode, 'gamepad_config': gamepad_config,
            'tcp_profiles_file': LaunchConfiguration('gamepad_tcp_profiles_file',
                                                   default=str(TCP_PROFILES_PATH)).perform(context)}])
        if input_source != 'external':
            node('piper_servo_tracking', 'gamepad_input', 'gamepad_input', [{
                'source': input_source, 'device': input_device,
                'link_verified': gamepad_link_verified,
                'mapping_verified': gamepad_mapping_verified}])
    else:
        common = {'config_file': config_file, 'control_config_file': control_file, 'mode': mode}
        preview = bool(visit and visit_settings['preview'])
        node('piper_servo_tracking', 'servo_guard', 'servo_guard',
             [moveit.robot_description, dict(common, visual_mode=bool(vision or visit),
                                           visit_mode=bool(visit) and not preview, visit_preview=preview)])
        if visit:
            node(None, sys.executable, 'servo_backend', [moveit.robot_description, common, {
                'visit_config': visit, 'visit_log_dir': LaunchConfiguration('visit_log_dir').perform(context),
                'simulation_joint6_offset': joint6_offset,
            }], arguments=['-m', 'scripts.task.aruco_board_visit.motion'])
        elif vision:
            node(None, sys.executable, 'servo_backend', [moveit.robot_description, common, vision_params],
                 arguments=['-m', 'scripts.task.visual_servo.backend'])
            source = LaunchConfiguration('sim_input').perform(context)
            if mode == 'sim':
                node(None, sys.executable, 'sim_board', [moveit.robot_description, {
                    'visual_config': vision, 'sim_input': source}],
                    arguments=['-m', 'scripts.task.visual_servo.scene'])
                if source == 'image':
                    node(None, sys.executable, 'sim_board_detector', [{'visual_config': vision}],
                         arguments=['-m', 'scripts.task.visual_servo.scene', 'detect', vision])
            if aruco[0] and (mode == 'real' or source == 'image'):
                node(None, sys.executable, 'visual_aruco', [{
                    'visual_config': vision, 'simulated_camera': mode == 'sim',
                }], arguments=['-m', 'scripts.task.visual_servo.aruco_detector'])
        else:
            node('piper_servo_tracking', 'servo_backend', 'servo_backend', [moveit.robot_description, common])
    if mode == 'real':
        node('agx_arm_ctrl', 'agx_arm_ctrl_single', 'agx_arm_ctrl_single_node', [{
            'can_port': config['can_port'], 'arm_type': 'piper_l',
            'effector_type': driver_effector_type('piper_l', effector_type),
            'auto_enable': False, 'control_enabled': False, 'fast_mode': bool(config['fast_mode']),
            'pub_rate': 200, 'tcp_offset': list(map(float, tcp)), 'speed_percent': 0,
        }])
    if LaunchConfiguration('rviz').perform(context) == 'true':
        rviz_config = 'gamepad.rviz' if gamepad_mode else 'servo.rviz'
        rviz_path = Path(get_package_share_directory('piper_servo_tracking'))/'config'/rviz_config
        if vision or visit:
            display = yaml.safe_load(rviz_path.read_text())
            displays = display['Visualization Manager']['Displays'][0]['Displays']
            displays[:] = [d for d in displays if not d['Class'].endswith('/InteractiveMarkers')]
            if visit:
                displays[:] = [d for d in displays if not d['Class'].endswith(('/WorkspaceDisplay', '/TargetGhostDisplay'))]
                displays.append({'Class': 'moveit_rviz_plugin/PlanningScene', 'Name': '碰撞场景',
                                 'Value': True, 'Move Group Namespace': ns,
                                 'Planning Scene Topic': ns+'/monitored_planning_scene',
                                 'Robot Description': 'robot_description',
                                 'Scene Robot': {'Show Robot Visual': False, 'Show Robot Collision': False}})
                logs = Path(LaunchConfiguration('visit_log_dir').perform(context))
                display['Panels'][0]['Name'] = '四板模拟采摘'
            marker_topic = 'visit' if visit else 'vision'
            displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': '工具轴与板面法向',
                             'Value': True, 'Topic': {'Value': f'{ns}/{marker_topic}/markers'}})
            if vision and (mode == 'real' or source == 'image'):
                displays.append({'Class': 'rviz_default_plugins/Image', 'Name': '识别预览', 'Enabled': True,
                                 'Value': True, 'Topic': {'Value': f'{ns}/vision/preview',
                                                          'Reliability Policy': 'Best Effort'}})
            rviz_path = logs/('visit.rviz' if visit else 'visual.rviz')
            rviz_path.write_text(yaml.safe_dump(display, allow_unicode=True), encoding='utf-8')
        node('rviz2', 'rviz2', 'servo_rviz', model_parameters,
             arguments=['-d', str(rviz_path)])
    # A dead critical node/closed RViz ends the owned stack. run.py requests a stop before teardown.
    # Keep watchdog/driver alive for failure detection and hold before launch tears down peers.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=[TimerAction(
        period=2., actions=[EmitEvent(event=Shutdown(reason='Servo task process exited'))])])) for n in nodes]
    control_log = f'Cartesian control source: {config["control_config"]}; algorithm={config["control"]["algorithm"]}'
    if config['control_legacy_overrides']:
        control_log += f'; legacy flat overrides applied, effective snapshot: {control_file}'
    actions = [LogInfo(msg=control_log)]+handlers+nodes+spawners
    timing_file = LaunchConfiguration('gamepad_can_timing_file', default='').perform(context)
    if gamepad_mode and mode == 'real' and timing_file:
        from scripts.tools.monitoring.read_joint_angles import FILTER_MASK, POSITION_IDS
        candump = shutil.which('candump')
        if candump:
            filters = ','.join(f'{can_id:03X}:{FILTER_MASK:X}' for can_id in POSITION_IDS)
            actions.append(ExecuteProcess(cmd=[candump, '-f', timing_file, f'{config["can_port"]},{filters}'],
                                          name='gamepad_can_timing', output='screen'))
        else:
            actions.append(LogInfo(msg='未找到 can-utils 的 candump，无法记录 CAN 分组接收时间'))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('piper_servo_tracking'))
    ros_home = Path(os.environ.get('PIPERL_ROOT',str(Path.cwd())))/'outputs/ros_home'
    (ros_home/'locks').mkdir(parents=True,exist_ok=True)
    return LaunchDescription([
        SetEnvironmentVariable(name='ROS_HOME',value=str(ros_home)),
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim', 'real']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=str(share/'config/config.yaml')),
        DeclareLaunchArgument('effector_type', default_value='', choices=['', *PASSIVE_EFFECTORS]),
        DeclareLaunchArgument('control_config', default_value=''),
        DeclareLaunchArgument('visual_config', default_value=''),
        DeclareLaunchArgument('visual_log_dir', default_value=str(ros_home.parent/'tasks/visual_servo')),
        DeclareLaunchArgument('handeye_dir', default_value=''),
        DeclareLaunchArgument('visit_config', default_value=''),
        DeclareLaunchArgument('visit_log_dir', default_value=''),
        DeclareLaunchArgument('sim_input', default_value='pose', choices=['pose', 'image']),
        DeclareLaunchArgument('gamepad', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gamepad_config', default_value=''),
        DeclareLaunchArgument('gamepad_can_timing_file', default_value=''),
        DeclareLaunchArgument('gamepad_tcp_profiles_file', default_value=str(TCP_PROFILES_PATH)),
        DeclareLaunchArgument('gamepad_input_source', default_value='fixture', choices=['evdev','fixture','external']),
        DeclareLaunchArgument('gamepad_device', default_value=''),
        DeclareLaunchArgument('gamepad_link_verified', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gamepad_mapping_verified', default_value='false', choices=['true','false']),
        OpaqueFunction(function=build),
    ])
