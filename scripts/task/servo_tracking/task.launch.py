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
from servo_tracking.clearance import SELF_THRESHOLD
from servo_tracking.cartesian_control import TRACKING_MODES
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
    predictive = LaunchConfiguration('visual_predictive', default='false').perform(context) == 'true'
    movej = LaunchConfiguration('visual_executor', default='mit').perform(context) == 'movej'
    if config['control']['joint_command_mode'] == 'movej_tracking' and not movej:
        raise ValueError('MoveJ 执行必须明确选择 visual_executor=movej')
    if movej and (not vision or not predictive or config['fast_mode']):
        raise ValueError('MoveJ 跟踪仅支持视觉预测和 fast_mode=false')
    marker_display = (mode == 'sim' and not (vision or visit or gamepad_mode)
                      and config['control']['position_normal']
                      and LaunchConfiguration('rviz').perform(context) == 'true')
    if predictive and not vision:
        raise ValueError('视觉预测需要 visual_config')
    if mode == 'real' and config['control']['hierarchical_ik'] and not predictive:
        raise ValueError('实机分层逆解仅支持显式启用的视觉预测跟踪')
    camera_arg = LaunchConfiguration('live_camera_joints', default='').perform(context)
    live = bool(camera_arg)
    if live and (not vision or mode != 'sim' or visit or gamepad_mode):
        raise ValueError('实景预演仅可用于视觉任务的模拟执行栈')
    if visit and (vision or gamepad_mode):
        raise ValueError('四板访问需要独占执行栈')
    if visit:
        visit_settings = yaml.safe_load(Path(visit).read_text(encoding='utf-8'))
        if 'observation_q' not in visit_settings:
            raise ValueError('访问模式仅接受四板任务配置')
        if visit_settings['mode'] != mode or visit_settings['tcp_offset'] != config['tcp_offset']:
            raise ValueError('四板访问的执行模式或工作 TCP 与启动配置不一致')
    replay = False
    vision_params = {}
    if vision:
        import numpy as np
        from scripts.task.visual_servo.aruco import aruco_settings
        from scripts.task.visual_servo.geometry import settings, calibration, validate_control_mode, uses_joint_qp
        if gamepad_mode:
            raise ValueError('视觉跟踪与手柄不能同时占用执行栈')
        visual = settings(vision)
        predictor = LaunchConfiguration('visual_predictor', default='').perform(context)
        if predictor and not visual.get('movej_candidate'):
            raise ValueError('visual_predictor 仅用于 real-movej')
        from scripts.task.visual_servo.movej_candidate import check_profile
        check_profile(visual, mode, 'movej' if movej else 'mit', config['rate'])
        validate_control_mode(visual, 'live-sim' if live else mode, predictive)
        trial = LaunchConfiguration('trial_trajectory', default='').perform(context)
        if live and trial:
            raise ValueError('实景预演禁止模拟轨迹源')
        if trial:
            from scripts.task.servo_tracking.trial_trajectory import PROFILES, FREEHAND
            if trial not in (*PROFILES, *FREEHAND) or visual['tracking_mode'] != 'center_only':
                raise ValueError('轨迹试验要求有效档位及 center_only 模式')
            if trial in FREEHAND and (mode != 'sim' or not LaunchConfiguration('freehand_session').perform(context)):
                raise ValueError('自由摆板记录仅可用于仿真')
        acceleration_arg = LaunchConfiguration('visual_linear_acceleration', default='').perform(context)
        if acceleration_arg:
            acceleration = float(acceleration_arg)
            if not np.isfinite(acceleration) or acceleration <= 0:
                raise ValueError('视觉平动加速度必须为有限正数')
            visual['linear_acceleration_mps2'] = acceleration
        aruco = aruco_settings(visual, sim=mode == 'sim' and not live)
        directory = LaunchConfiguration('handeye_dir', default='').perform(context)
        replay = 'sim_replay' in visual
        sim_source = 'pose' if visual.get('pose_source') == 'sim_current' else 'image'
        if visual.get('pose_source') == 'rgb_pnp' and (trial or
                (mode == 'sim' and LaunchConfiguration('sim_input').perform(context) != 'image')):
            raise ValueError('PnP 仅支持彩色图像输入')
        if replay and (mode != 'sim' or live or trial or
                       LaunchConfiguration('sim_input').perform(context) != sim_source):
            raise ValueError(f'实机特性仿真需要独立 sim、{sim_source}')
        if mode != 'sim' or live:
            calibration(visual, directory)
        else:
            directory = ''
        tcp_file = LaunchConfiguration('visual_tcp_file', default='').perform(context) or visual.get('tcp_file')
        if mode == 'sim' and not live and not trial:
            tcp_file = None
        logs = Path(LaunchConfiguration('visual_log_dir').perform(context)).resolve()
        logs.mkdir(parents=True, exist_ok=True)
        control = dict(config['control'])
        if movej:
            if not uses_joint_qp(visual) or control['joint_command_mode'] != 'movej_tracking':
                raise ValueError('MoveJ 跟踪需要统一关节 QP 和对应执行配置')
        if uses_joint_qp(visual):
            # The persisted snapshot and Guard must see the backend's effective gain.
            control['gains']['feedforward_p']['orientation_gain'] = visual.get('normal_gain', visual.get('sim_normal_gain'))
            if 'tracking_response_s' in visual:
                control['tracking_response_s'] = visual['tracking_response_s']
        control['linear_speed'] = min(control['linear_speed'], visual['linear_speed_mps'])
        if trial in ('freehand150', 'freehand180'):
            control['linear_speed'] = .30 if trial == 'freehand150' else .36
        cap_arg = LaunchConfiguration('trial_linear_cap_mm_s', default='').perform(context)
        if cap_arg:
            if (trial or cap_arg not in ('150', '180') or visual['tracking_mode'] != 'center_only'
                    or visual['default_speed_scale'] != .5 or
                    LaunchConfiguration('visual_record_trial').perform(context) != 'true'):
                raise ValueError('速度对照要求记录开启、中心跟踪、50% 初始倍率和正常观测源')
            control['linear_speed'] = int(cap_arg)/1000/.5
        control['angular_speed'] = min(control['angular_speed'], float(np.deg2rad(visual['angular_speed_deg_s'])))
        for key, limit in (('linear_acceleration', visual['linear_acceleration_mps2']),
                           ('angular_acceleration', float(np.deg2rad(visual['angular_acceleration_deg_s2'])))):
            control[key] = limit if control[key] is None else min(control[key], limit)
        control_path = logs/'control.yaml'
        control_path.write_text(yaml.safe_dump(control))
        config = load_config(config_file, control_path)
        if tcp_file:
            from scripts.tools.tcp_calibration.session import profile_from_file
            from scripts.tools.tcp_calibration.solver import moveit_offset
            config['tcp_offset'] = moveit_offset(profile_from_file(tcp_file))
        vision_params = dict(sim_image_input=(mode == 'sim' and LaunchConfiguration('sim_input', default='pose').perform(context) == 'image'),
                             work_tcp_file=tcp_file or '', visual_config=vision, visual_log_dir=str(logs), handeye_dir=directory,
                             record_control_trial=bool(acceleration_arg or trial or
                                 LaunchConfiguration('visual_record_trial').perform(context) == 'true'),
                             requested_linear_acceleration=float(visual['linear_acceleration_mps2']))
        if predictor:
            vision_params['visual_predictor'] = predictor
        if (mode == 'sim' and not live and vision_params['sim_image_input'] and visual.get('sim_local_rgbd')
                and visual.get('pose_source') != 'rgb_pnp'):
            vision_params['sim_image_history'] = True
        if live:
            from servo_tracking.core import vector
            camera_joints = vector(yaml.safe_load(camera_arg), 6).tolist()
            config['initial_joints'] = camera_joints
            vision_params.update(live_camera=True, camera_joints_rad=camera_joints)
        if trial:
            vision_params.update(trial_trajectory=trial,
                trial_axis='base_'+LaunchConfiguration('trial_axis').perform(context),
                trial_zero_feedforward=LaunchConfiguration('trial_zero_feedforward').perform(context) == 'true',
                trial_braking_delay=float(LaunchConfiguration('trial_braking_delay').perform(context)
                                          or visual['linear_braking_delay_s']))
            if trial in FREEHAND:
                vision_params['freehand_session'] = LaunchConfiguration('freehand_session').perform(context)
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
    mode_effector = configured_effector.get('real' if live else mode, 'none') if isinstance(configured_effector, dict) else configured_effector
    effector_type = LaunchConfiguration('effector_type', default='').perform(context) or mode_effector
    if predictive:
        control = config['control']
        if (live or trial or control['joint_command_mode'] not in TRACKING_MODES
                or control['algorithm'] != 'feedforward_p' or not control['joint_jerk_limit']
                or not all(control[key] for key in ('hierarchical_ik', 'independent_braking',
                                                    'acceleration_feedforward', 'adaptive_estimator'))):
            raise ValueError('视觉预测需要连续观测和完整连续预测配置')
        if mode == 'real':
            from scripts.task.visual_servo.geometry import validate_real_predictive
            validate_real_predictive(visual, effector_type, tcp_file)
            if LaunchConfiguration('rviz').perform(context) != 'true':
                raise ValueError('实机预测跟踪要求 RViz 面板在线')
    if effector_type not in PASSIVE_EFFECTORS:
        raise ValueError('effector_type 必须为 none 或 d405_connector')
    coordinates = config.get('simulation_joint_coordinates', 'nominal')
    if coordinates not in ('nominal', 'calibrated', 'driver'):
        raise ValueError('simulation_joint_coordinates 必须为 nominal、calibrated 或 driver')
    # The same fixed installation and driver-reported J6 zero as standalone
    # servo_tracking. The pure simulation still only creates a mock controller.
    visual_tool = (vision and mode == 'sim' and not live and not trial and effector_type == 'd405_connector'
                   and coordinates != 'calibrated')
    if visual_tool:
        from scripts.piperl.robot_model import d405_front_tcp
        config['tcp_offset'] = d405_front_tcp()
        config['simulation_joint_coordinates'] = coordinates = 'driver'
        print('D405 视觉仿真使用驱动零位，工作 TCP (m, rad)', config['tcp_offset'], flush=True)
    driver_mount = coordinates == 'driver'
    if driver_mount and not visual_tool and (vision or visit or gamepad_mode or mode != 'sim' or effector_type != 'd405_connector'):
        raise ValueError('driver 坐标仅适用于纯仿真 D405 伺服')
    joint6_offset = simulation_joint6_offset('piper_l') if mode == 'sim' and not live and not driver_mount else 0.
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
    if vision or gamepad_mode or rebase_positions or effector_type != configured_effector:
        config['control_config'] = control_file
        config['effector_type'] = effector_type
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_task_', delete=False) as effective:
            yaml.safe_dump(config, effective)
            config_file = effective.name
    initial = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='piper_servo_initial_', delete=False)
    yaml.safe_dump({'initial_positions': dict(zip(JOINTS, config['initial_joints']))}, initial)
    initial.close()
    tcp = config['tcp_offset']
    # Predictive vision and MoveIt must use the same physical connector meshes.
    vision_probe = predictive and effector_type == 'd405_connector'
    description = configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l', effector_type=effector_type, tcp_offset=tcp, real_model=mode == 'real' or live or driver_mount,
        initial_positions_file=initial.name, effector_collisions=(mode == 'sim' and not live) or bool(visit) or vision_probe,
    )
    moveit = (description.robot_description_kinematics(file_path='config/kinematics.yaml')
              .joint_limits(file_path='config/joint_limits.yaml')
              .planning_pipelines(default_planning_pipeline='ompl',
                                  pipelines=['ompl'])
              .trajectory_execution(file_path='config/moveit_controllers_none.yaml')
              .to_moveit_configs())
    if vision_probe:
        if not has_d405_collisions(ET.fromstring(moveit.robot_description['robot_description'])):
            raise ValueError('视觉预测缺少 D405 与连接件碰撞体')
        from _piper_clearance import ConnectorDistance  # Check the binary before starting any driver.
        vision_params.update(moveit.robot_description_semantic)
    if visit and mode == 'real' and not visit_settings['preview'] and not visit_settings.get('attached'):
        model = ET.fromstring(moveit.robot_description['robot_description'])
        if not has_d405_collisions(model):
            raise ValueError('实机四板访问需加载末端连接件与 D405 的碰撞体，或在场景 attached 中配置实物')
    apply_simulation_zero(moveit, joint6_offset)
    for name, limit in zip(JOINTS, joint_speed_limits(config)):
        moveit.joint_limits['robot_description_planning']['joint_limits'][name].update(
            has_velocity_limits=True, max_velocity=float(limit),
            has_acceleration_limits=True, max_acceleration=float(config['joint_acceleration']))
    jerk_limit = config['control']['joint_jerk_limit']
    if jerk_limit is not None:
        if gamepad_mode or config['control']['algorithm'] != 'feedforward_p' or config['control']['attitude_backstepping']:
            raise ValueError('速度伺服预设要求前馈 P 控制且不支持手柄模式')
    ns = '/piper_servo'
    feedback = ns + ('/feedback/joint_states' if mode == 'real' else '/commanded_joint_states')
    servo_feedback = ns+'/guard/servo_joint_states' if (vision or visit or gamepad_mode) and mode == 'real' else feedback
    remaps = [('/tf', ns+'/tf'), ('/tf_static', ns+'/tf_static'), ('joint_states', feedback)]
    model_parameters = [moveit.robot_description, moveit.robot_description_semantic,
                        moveit.robot_description_kinematics, moveit.joint_limits]
    nodes = []
    def node(package, executable, name, params, mappings=None, arguments=None, additional_env=None):
        action = Node(package=package, executable=executable, name=name, namespace=ns,
                      parameters=params, remappings=remaps+(mappings or []), arguments=arguments or [],
                      additional_env=additional_env, output='screen')
        nodes.append(action)
        return action
    # MoveGroup plans only; the watchdog owns the controller's action executor.
    group_env = {}
    if marker_display or (vision and predictive and uses_joint_qp(visual)):
        # Keep the action client's callback types loaded through rclcpp teardown.
        from ament_index_python.packages import get_package_prefix
        manager = Path(get_package_prefix('moveit_simple_controller_manager'))/'lib/libmoveit_simple_controller_manager.so'
        if manager.is_file():
            group_env['LD_PRELOAD'] = (str(manager)+' '+os.environ.get('LD_PRELOAD', '')).strip()
    node('moveit_ros_move_group', 'move_group', 'move_group', [moveit.to_dict(), {
        'allow_trajectory_execution': False, 'publish_robot_description_semantic': True,
        'publish_planning_scene': True, 'publish_geometry_updates': True,
        'publish_state_updates': True, 'publish_transforms_updates': True,
    }], additional_env=group_env)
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
        remappings=[('joint_states', ns+('/sim/mock_joints' if replay else '/commanded_joint_states')), ('robot_description', ns+'/robot_description')], output='screen')
    nodes.append(controller)
    if replay:
        node(None, sys.executable, 'sim_actuator', [{'visual_config': vision}],
             arguments=['-m', 'scripts.task.visual_servo.sim_actuator'])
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
        'self_collision_proximity_threshold': SELF_THRESHOLD, 'scene_collision_proximity_threshold': .025,
        'joint_limit_margins': [config['joint_margin']], 'incoming_command_timeout': config['command_timeout'],
        # Keep the solved TCP direction through the last bound check. The
        # gamepad guard keeps the session open on JOINT_BOUND, so a fresh
        # inward request can retreat without unlocking or restarting.
        'halt_all_joints_in_joint_mode': True,
        # Native JOINT_JOG skips Cartesian condition-number scaling while the
        # shared official output path retains collisions and joint constraints.
        'publish_joint_positions': True, 'publish_joint_velocities': True,
        # Guard shapes the final velocity; stacking both filters delays reversals.
        'use_smoothing': jerk_limit is None, 'smoothing_filter_plugin_name': 'online_signal_smoothing::AccelerationLimitedPlugin',
        'apply_twist_commands_about_ee_frame': True,
    }
    if jerk_limit is not None:
        # MultiArray mode seeds each Servo update from the monitored robot state.
        servo.update(command_out_type='std_msgs/Float64MultiArray',
                     command_out_topic=ns+('/servo/movej_velocity' if movej else '/servo/mit_velocity'),
                     publish_joint_positions=False)
    servo_process = node('moveit_servo', 'servo_node', 'servo_node', model_parameters + [
        {'moveit_servo': servo, 'update_period': 1./config['rate'], 'planning_group_name': 'arm'}])
    mit_only = bool(not movej and mode == 'real' and vision and visual.get('pose_source') == 'rgb_pnp')
    if mit_only and (jerk_limit is None or not predictive or not uses_joint_qp(visual)
                     or config['control']['joint_command_mode'] != 'mit_tracking'):
        raise ValueError('实机 PnP 必须使用独占 MIT 跟踪')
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
        if (mode == 'sim' and not vision and not visit and effector_type == 'd405_connector'
                and config['control']['hierarchical_ik'] and config['control']['joint_command_mode'] == 'mit_tracking'):
            common.update(moveit.robot_description_semantic)
        preview = bool(visit and visit_settings['preview'])
        filter_kind = visual.get('joint_filter', 'boxcar') if vision and uses_joint_qp(visual) else 'boxcar'
        node('piper_servo_tracking', 'servo_guard', 'servo_guard',
             [moveit.robot_description, dict(common, visual_mode=bool(vision or visit),
                                           visual_joint_filter=filter_kind, mit_only=mit_only,
                                           visit_mode=bool(visit) and not preview, visit_preview=preview)])
        if visit:
            node(None, sys.executable, 'servo_backend', [moveit.robot_description, common, {
                'visit_config': visit, 'visit_log_dir': LaunchConfiguration('visit_log_dir').perform(context),
                'simulation_joint6_offset': joint6_offset,
            }], arguments=['-m', 'scripts.task.aruco_board_visit.motion'])
        elif vision:
            node(None, sys.executable, 'servo_backend', [moveit.robot_description, common, vision_params],
                 arguments=['-m', 'scripts.task.visual_servo.trial_backend' if trial else 'scripts.task.visual_servo.backend'])
            source = LaunchConfiguration('sim_input').perform(context)
            local_rgbd = (mode == 'sim' and not live and source == 'image' and visual.get('sim_local_rgbd'))
            if mode == 'sim' and not live and not trial:
                node(None, sys.executable, 'sim_board', [moveit.robot_description, {
                    'board_reference_joints': config['initial_joints'], 'visual_config': vision, 'sim_input': source, 'handeye_dir': directory, 'work_tcp_offset': list(map(float, tcp))}],
                    arguments=['-m', 'scripts.task.visual_servo.scene'])
                if source == 'image' and not local_rgbd:
                    node(None, sys.executable, 'sim_board_detector', [{'visual_config': vision}],
                         arguments=['-m', 'scripts.task.visual_servo.scene', 'detect', vision])
            if not trial and not local_rgbd and aruco[0] and (mode == 'real' or live or source == 'image'):
                node(None, sys.executable, 'visual_aruco', [{
                    'visual_config': vision, 'simulated_camera': mode == 'sim' and not live,
                    **({'pnp_log_dir': str(logs)} if mode == 'real' and visual.get('pose_source') == 'rgb_pnp' else {}),
                }], arguments=['-m', 'scripts.task.visual_servo.aruco_detector'])
        else:
            node('piper_servo_tracking', 'servo_backend', 'servo_backend',
                 [moveit.robot_description, common, {'sim_marker_display': marker_display}])
    if mode == 'real':
        driver_params = [{
            'can_port': config['can_port'], 'arm_type': 'piper_l',
            'effector_type': driver_effector_type('piper_l', effector_type),
            'auto_enable': False, 'control_enabled': False, 'fast_mode': bool(config['fast_mode']),
            'pub_rate': 200, 'tcp_offset': list(map(float, tcp)), 'speed_percent': 0,
        }]
        if jerk_limit is None or movej:
            node('agx_arm_ctrl', 'agx_arm_ctrl_single', 'agx_arm_ctrl_single_node', driver_params)
        else:
            gains = config['control']
            if gains['mit_kp'] is None or gains['mit_kd'] is None:
                raise ValueError('实机 MIT 需要在控制配置填写六轴 mit_kp 和 mit_kd')
            from servo_tracking.core import RobotModel
            model = RobotModel(moveit.robot_description['robot_description'])
            driver_params[0].update(mit_only=mit_only, visual_zero_start=bool(vision and not visit), mit_kp=gains['mit_kp'], mit_kd=gains['mit_kd'],
                                    mit_lower=model.lower.tolist(), mit_upper=model.upper.tolist(),
                                    mit_acceleration=float(config['joint_acceleration']), mit_jerk=float(jerk_limit),
                                    mit_following_error_rad=gains['mit_following_error_rad'])
            if vision and predictive and uses_joint_qp(visual):
                driver_params[0]['mit_static_hold_monitor'] = True
            driver_path = Path(os.environ['PIPERL_ROOT'])/'scripts/task/servo_tracking/bin/agx_arm_ctrl_single_node.py'
            node(None, sys.executable, 'agx_arm_ctrl_single_node', driver_params, arguments=[str(driver_path)])
    if LaunchConfiguration('rviz').perform(context) == 'true':
        rviz_env = {}
        rviz_config = 'gamepad.rviz' if gamepad_mode else 'servo.rviz'
        rviz_path = Path(get_package_share_directory('piper_servo_tracking'))/'config'/rviz_config
        if vision or visit or marker_display:
            display = yaml.safe_load(rviz_path.read_text())
            displays = display['Visualization Manager']['Displays'][0]['Displays']
            if marker_display:
                display['Panels'][0]['Name'] = '五维伺服与单点'
                logs = Path(LaunchConfiguration('servo_log_dir').perform(context))
                logs.mkdir(parents=True, exist_ok=True)
            else:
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
            if vision and not visit and not trial and local_rgbd:
                from scripts.task.common.sim_display import software_renderer, tracking_camera
                if software_renderer():
                    rviz_env.update(LIBGL_ALWAYS_SOFTWARE='1',
                                    LP_NUM_THREADS=os.environ.get('LP_NUM_THREADS', '3'),
                                    QT_X11_NO_MITSHM=os.environ.get('QT_X11_NO_MITSHM', '1'))
                    print('RViz 使用 Mesa 软件渲染，保留同帧仿真目标与反馈', flush=True)
                settings_dir = Path.home()/'.rviz2'
                if not os.access(settings_dir if settings_dir.exists() else Path.home(), os.W_OK):
                    (logs/'rviz_home'/'.rviz2').mkdir(parents=True, exist_ok=True)
                    rviz_env['HOME'] = str(logs/'rviz_home')
                tracking_camera(display)
            if marker_display or (vision and not visit and not trial and local_rgbd):
                # One render update for both robots. TF and approved IK advance on different clocks.
                from scripts.task.common.sim_display import paired_robots
                paired_robots(display)
            else:
                marker_topic = 'visit' if visit else 'vision'
                displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': '工具轴与板面法向',
                                 'Value': True, 'Topic': {'Value': f'{ns}/{marker_topic}/markers'}})
            if vision and (mode == 'real' or live or source == 'image'):
                displays.append({'Class': 'rviz_default_plugins/Image', 'Name': '识别预览', 'Enabled': True,
                                 'Value': True, 'Topic': {'Value': f'{ns}/vision/preview',
                                                          'Reliability Policy': 'Best Effort'}})
            rviz_path = logs/('marker.rviz' if marker_display else 'visit.rviz' if visit else 'visual.rviz')
            rviz_path.write_text(yaml.safe_dump(display, allow_unicode=True), encoding='utf-8')
        node('rviz2', 'rviz2', 'servo_rviz', model_parameters,
             arguments=['-d', str(rviz_path)], additional_env=rviz_env)
    # A dead critical node/closed RViz ends the owned stack. run.py requests a stop before teardown.
    # Keep watchdog/driver alive for failure detection and hold before launch tears down peers.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n, on_exit=[TimerAction(
        period=2., actions=[EmitEvent(event=Shutdown(reason='Servo task process exited'))])])) for n in nodes]
    control_log = f'Cartesian control source: {config["control_config"]}; algorithm={config["control"]["algorithm"]}'
    if config['control_legacy_overrides']:
        control_log += f'; legacy flat overrides applied, effective snapshot: {control_file}'
    if replay:
        # Replay requires the mock joint source before MoveIt's state monitor starts.
        nodes.remove(servo_process)

        def start_mock_servo(event, context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason='Mock joint state broadcaster failed'))]
            return [servo_process]

        handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=spawners[0], on_exit=start_mock_servo)))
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
        DeclareLaunchArgument('visual_executor', default_value='mit', choices=['mit', 'movej']),
        DeclareLaunchArgument('visual_predictor', default_value='', choices=['', 'frame', 'metric']),
        DeclareLaunchArgument('visual_predictive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('visual_record_trial', default_value='false'),
        DeclareLaunchArgument('trial_trajectory', default_value=''),
        DeclareLaunchArgument('trial_linear_cap_mm_s', default_value=''),
        DeclareLaunchArgument('freehand_session', default_value=''),
        DeclareLaunchArgument('trial_axis', default_value='y'),
        DeclareLaunchArgument('trial_zero_feedforward', default_value='false'),
        DeclareLaunchArgument('trial_braking_delay', default_value=''),
        DeclareLaunchArgument('visual_linear_acceleration', default_value=''),
        DeclareLaunchArgument('visual_tcp_file', default_value=''),
        DeclareLaunchArgument('live_camera_joints', default_value=''),
        DeclareLaunchArgument('visual_config', default_value=''),
        DeclareLaunchArgument('servo_log_dir', default_value=str(ros_home.parent/'servo_tracking')),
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
