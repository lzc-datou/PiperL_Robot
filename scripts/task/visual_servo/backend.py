"""Camera target tracking with the project's Servo, MoveIt IK and independent Guard."""
from dataclasses import replace
import json
from pathlib import Path
import time

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from piper_servo_tracking.msg import ArucoFrame
from piper_servo_tracking.srv import SelectVisualTarget, VisionMotion
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64, Header
from visualization_msgs.msg import Marker, MarkerArray

from servo_tracking.cartesian_control import TRACKING_MODES, CartesianController, DirectPBVS
from servo_tracking.core import JOINTS, capped, damped_joint_velocity, joint_speed_limits, pose_error, vector
from servo_tracking.task_priority import normal_error
from servo_tracking.node import Backend, main, pose_message
from scripts.task.common.target_observation import base_observation
from scripts.task.common.servo.joint_velocity import brake_duration
from scripts.tools.gamepad_control.motion import braking_speed, limit_joint_velocity
from scripts.tools.handeye_calibration.chessboard import PROJECTION_QOS
from .aruco import AUTO_ID, PREVIEW_TOPIC, ArucoSelection, aruco_settings, camera_target, frame_topic
from .metric_motion import MotionPreview
from .frame_motion import ApprovedFrames
from .geometry import (approach_locked_plane, StillBoard, DepthTargetGeometry, TargetGeometry, WristReach, calibration, joint_boundary, matrix, nearby_poses, pose7,
                       settings, uses_joint_qp, validate_control_mode, workspace_reason, approved_step_jump, TargetContinuity, stabilize_goal, POSE_TOPIC, SIM_TOPIC)
from .observation import (AlphaBetaCenter, CenterVelocity, ExposureReader, WorkpointMotion,
                          Observations, position_feedforward, stamp_seconds)
from .clock_health import clock_offset, exposure_monotonic
from .progress import FrozenProgress
from .velocity import stopping_envelope, tracking_step
from .visibility import BoardView, CornerMotion
from .movej_candidate import check_lens, reference_lens
from .roll_relief import RollRelief
from scripts.task.common.servo.feedback import ExposureController, target_feedback
from scripts.task.common.servo.target import TrackingTarget
from .constrained_control import KinematicsCache, VisualQP

LABEL = ('位置跟踪', '位置跟踪 · 法向对准')
DELAY_HOLD = '棋盘位姿无效或持续迟到'
LOST_HOLD = '棋盘暂不可见'
ARRIVED_HOLD = '已到达最后可见目标'
NEARBY_HOLD = '已到达丢板前已验证的接近点'
STALLED_HOLD = '最后可见目标受限，续行无有效进展'
IK_HOLD = '当前目标暂不可达'
WRIST_HOLD = '当前腕部构型对齐停滞，请移动板子或停跟踪后调整起始姿态'
VISION_HOLDS = (WRIST_HOLD, DELAY_HOLD, LOST_HOLD, ARRIVED_HOLD, NEARBY_HOLD, STALLED_HOLD, IK_HOLD)
NATIVE_BOUND = 'Servo 关节边界'
GUARD_PREPARING = ('takeover', 'pausing', 'syncing', 'resetting', 'prepared')


def pnp_status(detail, branch, angle):
    """RViz shows the first line on the dock and the full state on hover."""
    if detail == branch:
        mode = '跟踪'
    elif detail == '预览 · '+branch:
        mode = '预览'
    else:
        return detail  # Keep warnings, stops and active constraints first.
    return f'PnP {mode} · 法向偏差 {angle:.1f}°\n{detail}'


class VisualBackend(Backend):
    visual_mode = True
    target_type = 'chessboard'
    j4_brake_reserve = 0.
    live_camera = False
    fixed_camera_pose = None
    last_preview_received = None
    normal_task_active = False
    frame_predictor = None
    pose_retry_until = None
    pending_visual_hold = None
    last_jog_tick = None
    tick_started = None
    connector_gap_mm = None
    clearance_scale = 1.

    def configure_visual_control(self):
        predictive = self.priority is not None and self.velocity_servo
        validate_control_mode(self.visual, 'live-sim' if self.live_camera else self.mode, predictive)
        self.persistent_executor = uses_joint_qp(self.visual)
        if self.persistent_executor:
            if self.mode == 'real' and (self.sim_image_input or self.connector is None):
                raise ValueError('实机 QP 需要真实相机和连接件间距检测')
            self.priority = VisualQP()
            self.priority.preview_braking = self.mode == 'sim' and bool(self.visual.get('square_motion'))
            self.model = KinematicsCache(self.model)
            gain = self.visual.get('normal_gain', self.visual.get('sim_normal_gain'))
            self.config['control']['gains']['feedforward_p']['orientation_gain'] = gain
            if 'tracking_response_s' in self.visual:
                self.config['control']['tracking_response_s'] = self.visual['tracking_response_s']
            self.controller = ExposureController(self.config['control'], nominal_period=1./self.config['rate'])
            self.controller.prediction_gain = self.visual.get('sim_prediction_gain', self.visual.get('metric_prediction_gain'))
        elif self.visual.get('sim_servo') == 'simplified':
            self.controller = ExposureController(self.config['control'])
        self.still_board = (StillBoard(self.visual) if self.persistent_executor
                            and (self.visual.get('pose_source') not in ('rgb_pnp', 'sim_current')
                                 or getattr(self, 'frame_predictor', None) is not None)
                            and (self.mode == 'real' or 'sim_replay' in self.visual)
                            and self.visual['tracking_mode'] == 'normal_align' else None)
        self.wrist_progress = FrozenProgress(self.visual) if self.persistent_executor else None
        self.wrist_detail = ''
        self.clock_baseline = clock_offset() if self.mode == 'real' else None
        self.clock_issue = ''
        self.corner_motion = CornerMotion() if self.visual.get('dynamic_view') else None

    def __init__(self):
        super().__init__()
        self.visual = settings(self.declare_parameter('visual_config', '').value)
        override = self.declare_parameter('visual_predictor', '').value
        if self.visual.get('movej_candidate'):
            from .movej_candidate import check_profile
            if override:
                self.visual['prediction']['method'] = override
            mode = self.config['control']['joint_command_mode']
            check_profile(self.visual, self.mode, 'movej' if mode == 'movej_tracking' else mode, self.config['rate'])
            if self.visual['prediction']['method'] == 'frame':
                self.frame_predictor = ApprovedFrames(self.visual)
        elif override:
            raise ValueError('实机 MoveJ 以外不支持切换预测器')
        self.velocity_servo = self.config['control']['joint_command_mode'] in TRACKING_MODES
        self.j4_brake_reserve = np.deg2rad(self.visual['j4_brake_reserve_deg']) if self.velocity_servo else 0.
        if self.velocity_servo:
            self.visual['motion_lead_s'] = 0.
            self.visual['feedforward_gain'] = self.visual.get('mit_feedforward_gain', self.visual['feedforward_gain'])
        else:
            self.visual['motion_normal_fit'] = False
            self.controller = DirectPBVS(self.config['control'], linear_braking_delay_s=self.visual['linear_braking_delay_s'])
        self.visual['linear_acceleration_mps2'] = self.config['control']['linear_acceleration']
        self.sim_image_input = self.declare_parameter('sim_image_input', False).value
        self.live_camera = self.declare_parameter('live_camera', False).value
        mock_camera = self.mode == 'sim' and not self.live_camera
        # Only the mock position endpoint can opt into the fast motion estimator.
        fast = (mock_camera and self.config['control']['joint_command_mode'] == 'movej_tracking'
                and self.visual.get('sim_movej_preview', False))
        axis_only = fast and self.visual.get('sim_movej_axis_limits', False)
        if self.visual.get('sim_motion_preview') and not axis_only:
            raise ValueError('运动预测实验需要模拟 MoveJ 逐轴控制器')
        if fast:
            # Observation and feedforward ceilings, still subject to the same actuator limits.
            self.visual.update(feedforward_max_mps=.22, normal_goal_rate_deg_s=48.)
        self.configure_visual_control()
        if fast:
            self.controller.fast_preview = True
            self.controller.axis_limits = self.priority.axis_limits = axis_only
            self.priority.tilt_weight = .12 if self.visual.get('sim_motion_preview') else .035
        if self.velocity_servo and self.visual.get('pose_source') in ('rgb_pnp', 'sim_current'):
            # This control path uses the exposure-aligned P loop and achieved
            # QP twists, never the Cartesian integrator's anti-windup input.
            # Retain measured joints, trajectory tail, Guard and trial logs.
            for subscription in self.execution_observer_subscriptions:
                self.destroy_subscription(subscription)
            self.execution_observer_subscriptions = ()
            self.execution_observer = None
        self.target_type = self.visual['target']
        self.scale = self.visual['default_speed_scale']
        directory = self.declare_parameter('handeye_dir', '').value
        ec, frame, metadata = calibration(self.visual, directory, mock_camera,
                                          work_offset=self.config['tcp_offset'],
                                          urdf=self.get_parameter('robot_description').value if mock_camera else None)
        self.expected_lens = (reference_lens(metadata['directory'])
                              if self.visual.get('movej_candidate') else None)
        camera_joints = None
        if self.live_camera:
            camera_joints = self.declare_parameter('camera_joints_rad', [0.]*6).value
            self.model.check_joints(camera_joints)
            self.fixed_camera_pose = matrix(self.model.pose(camera_joints)) @ ec
        self.reach = WristReach(self.model)
        self.locked_rotation = None
        self.continuity = TargetContinuity(self.visual)
        if fast:
            self.continuity.metric.fast_preview = True
            self.continuity.metric.axis_limits = axis_only
        self.geometry = (TargetGeometry if self.continuity.single_pose else DepthTargetGeometry)(self.visual, ec)
        self.inputs = Observations(frame, self.visual)
        self.center_velocity = (AlphaBetaCenter if self.visual.get('center_alpha_beta') else CenterVelocity)(self.visual)
        self.workpoint_motion = WorkpointMotion(self.visual, adaptive=self.config['control']['adaptive_estimator'])
        self.roll_relief = (RollRelief() if self.velocity_servo and self.visual.get('roll_relief')
                            and self.visual['tracking_mode'] == 'normal_align' else None)
        self.motion_previews = {}
        self.trim_samples = {}
        self.acceleration_samples = {}
        self.jerk_samples = {}
        self.angular_feedforward_samples = {}
        self.trend_revisions = set()
        self.feedforward_samples = {}
        self.approval_time = self.approval_exposure = self.command_revision = None
        self.stationary_since = None
        self.resting = False
        self.last_visual_reference = None
        self.approved_sample_time = None
        self.linear_feedforward = np.zeros(3)
        self.aruco_options = aruco_settings(self.visual, sim=mock_camera)
        self.aruco_selection = ArucoSelection(self.visual['max_age_s'])
        self.aruco_ids = []
        self.aruco_stamp = 0.
        self.guard_received = 0.
        self.selection_stop_generation = 0
        self.source_subscriptions = []
        self.view = None
        self.view_source_ok = False
        self.view_margin = None
        self.view_limited = False
        self.source_ok = False
        self.board_gid = None
        self.miss_source_ok = False
        self.miss_stamp = self.miss_received = self.start_after = 0.
        self.frozen_revision = None
        self.frozen_progress = FrozenProgress(self.visual)
        self.input_reason = '等候相机与关节反馈'
        self.guard_info = {}
        self.raw_goal = self.goal = None
        self.stamp = self.received = self.gap = 0.
        self.waiting_frame = False
        self.deadlines = {}
        self.exposure_stamps = {}
        self.boundary = ''
        self.retreat = self.generation = 0
        self.retreat_stamp = 0.
        self.preparing = self.reopening = False
        self.hold_origin = None
        self.retreat_axes = []
        self.bound_approach = None
        self.bound_scale = 1.
        self.joint_constraint_scale = 1.
        self.workspace_constraint_scale = 1.
        self.unverified_since = None
        self.ik_wait_reason = ''
        self.nearby_revision, self.nearby_motion = -1, ''
        self.feedforward_restart_revision = -1
        self.approach_progress = FrozenProgress(self.visual)
        self.approach_goal = None
        self.motion_future = self.first_step = None
        self.marker_color = 'checking'
        self.measured = None
        self.last_command = np.zeros(6)
        self.last_joint_speed = np.zeros(6)
        self.joint_velocity_anchor = self.measured_joint_motion = self.queued_joint_motion = None
        self.joint_brake_reason = ''
        self.brake_sample = None
        self.recovery_weight = 1.
        self.linear_until = 0.
        self.previous_linear = np.zeros(3)
        self.vision_gate = self.create_client(VisionMotion, 'guard/vision_motion')
        self.validity = self.create_client(GetStateValidity, 'check_state_validity')
        self.markers = self.create_publisher(MarkerArray, 'vision/markers', 1)
        # A large preview must not queue ahead of joint feedback in the servo executor.
        self.local_rgbd = mock_camera and self.sim_image_input and self.visual.get('sim_local_rgbd', False)
        if self.local_rgbd:
            # The translucent workspace encloses the entire close-up view.
            # The panel can still show it on demand.
            self.workspace_visible = False
            self.publish_workspace()
        self.preview = None if self.local_rgbd else self.create_publisher(Image, PREVIEW_TOPIC, qos_profile_sensor_data)
        self.subscribe_source()
        self.log_dir = Path(self.declare_parameter('visual_log_dir', '').value)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        record_trial = self.declare_parameter('record_control_trial', False).value
        requested = self.declare_parameter('requested_linear_acceleration',
                                           float(self.visual['linear_acceleration_mps2'])).value
        self.trial_log = (self.log_dir/'control_ticks.jsonl').open('w', buffering=65536) if record_trial or self.mode == "real" else None
        self.controller.record_linear_trial = self.trial_log is not None
        self.trial_command = None
        self.record_trial_observations = record_trial
        self.trial_preview_id = None
        (self.log_dir/'configuration.json').write_text(json.dumps(dict(
            controller=type(self.controller).__name__,
            joint_acceleration_rad_s2=self.config['joint_acceleration'],
            joint_solver='joint_qp' if isinstance(self.priority, VisualQP) else
                         'hierarchical' if self.priority is not None else 'standard',
            dynamic_view=self.corner_motion is not None,
            hierarchical_ik=self.priority is not None, connector_avoidance=self.connector is not None,
            visual=self.visual, joint_command_mode=self.config['control']['joint_command_mode'], requested_linear_acceleration_mps2=requested, extrinsic=metadata, frame=frame, mode="live-sim" if self.live_camera else self.mode, camera_joints_rad=camera_joints,
            tcp_offset=self.config['tcp_offset'], work_tcp_file=self.declare_parameter('work_tcp_file', '').value,
            topic=self.topic), ensure_ascii=False, indent=2))
        self.log = (self.log_dir/'tracking.jsonl').open('a', buffering=1)
        self.recorded_guard_config = False
        self.endpoint_log = None
        if record_trial:
            self.endpoint_log = (self.log_dir/'execution_endpoint.jsonl').open('w', buffering=65536)
            self.endpoint_topic = ('control/movej_reference' if self.mode == 'sim' and
                                   self.config['control']['joint_command_mode'] == 'movej_tracking' else
                                   'control/mit_reference' if self.config['control']['joint_command_mode'] == 'mit_tracking' else
                                   'control/joint_states' if self.mode == 'real' else 'commanded_joint_states')
            self.create_subscription(JointState, self.endpoint_topic, self.record_endpoint, 100)
        self.create_service(SelectVisualTarget, 'vision/select_target', self.select_visual_target)
        self.create_subscription(JointState, 'guard/trajectory_tail', self.on_accepted_trajectory, 1)
        self.create_timer(.05, self.check_source)
        self.create_timer(.1, self.diagnostics)
        self.exposure_reader = None
        if self.continuity.single_pose:
            topic = 'feedback/joint_states' if self.mode == 'real' else 'commanded_joint_states'
            self.exposure_reader = ExposureReader(self, topic, self.model)
            self.inputs.exposure_joints = self.exposure_reader

    def record_endpoint(self, msg):
        if not self.active or not all(name in msg.name for name in JOINTS):
            return
        self.endpoint_log.write(json.dumps(dict(event='execution_endpoint', topic=self.endpoint_topic,
            stamp=stamp_seconds(msg), received_ros=self.clock_s(),
            positions=[msg.position[msg.name.index(name)] for name in JOINTS] if msg.position else None,
            velocities=[msg.velocity[msg.name.index(name)] for name in JOINTS] if msg.velocity else None,
            generation=self.generation, guard_epoch=self.guard_info.get('epoch'))) + '\n')

    def clock_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def subscribe_source(self):
        for subscription in self.source_subscriptions:
            self.destroy_subscription(subscription)
        if self.target_type == 'aruco':
            self.topic = frame_topic(self.visual)
            preview_topic = self.topic + '/preview'
            self.source_subscriptions = [self.create_subscription(ArucoFrame, self.topic, self.on_aruco_frame, 1)]
        else:
            self.topic = SIM_TOPIC if self.mode == 'sim' and not self.live_camera else POSE_TOPIC
            preview_topic = '/piper_servo/sim/result' if self.mode == 'sim' and not self.live_camera else '/handeye/chessboard/result'
            if self.visual['tracking_mode'] == 'center_only' and (self.mode == 'real' or self.live_camera or self.sim_image_input):
                self.topic += '/centers'
                self.source_subscriptions = [self.create_subscription(ArucoFrame, self.topic, self.on_chess_centers, 1)]
            else:
                self.source_subscriptions = [
                    self.create_subscription(PoseStamped, self.topic, self.on_board, 1),
                    self.create_subscription(Header, self.topic + '/not_visible', self.on_board_miss, 1)]
        self.source_subscriptions.append(self.create_subscription(
            CameraInfo, self.topic.removesuffix('/centers') + '/camera_info', self.on_camera_info, PROJECTION_QOS))
        # The QP ArUco detector publishes preview images straight to RViz.
        # Keep the relay for the independently launched chessboard source.
        direct = self.target_type == 'aruco' and self.visual.get('joint_solver') == 'unified'
        if not self.local_rgbd and not direct:
            self.source_subscriptions.append(self.create_subscription(
                Image, preview_topic, self.on_preview, qos_profile_sensor_data))

    def on_preview(self, image):
        if stamp_seconds(image) > self.start_after and image.header.frame_id == self.inputs.frame:
            self.last_preview_received = time.monotonic()
            self.preview.publish(image)

    def can_select_target(self):
        guard = self.guard_info
        generation = guard.get('stop_generation', -1)
        return (not self.active and self.guard_state == 'idle' and guard.get('gate_closed')
                and time.monotonic()-self.guard_received < .5
                and generation >= self.selection_stop_generation
                and (generation == 0 or guard.get('stop_confirmed')))

    def reset_board_history(self):
        if getattr(self, 'frame_predictor', None) is not None:
            self.frame_predictor.reset()
        metric = getattr(getattr(self, 'continuity', None), 'metric', None)
        if metric is not None:
            metric.reset()
        if getattr(self, 'still_board', None) is not None:
            self.still_board.reset()
        if getattr(self, 'wrist_progress', None) is not None:
            self.wrist_progress.reset()

    def clear_visual_target(self):
        self.pending_visual_hold = None
        self.pose_retry_until = None
        if getattr(self, 'roll_relief', None) is not None:
            self.roll_relief.reset()
        self.stationary_since = None
        self.resting = False
        self.last_visual_reference = None
        self.revoke_visual_command()
        self.inputs.pending = self.inputs.last_delayed = None
        self.inputs.last_input = 0.
        self.start_after = self.clock_s()
        self.miss_stamp = self.miss_received = self.stamp = self.received = self.gap = 0.
        self.target = self.goal = self.raw_goal = self.preview_q = None
        self.geometry.reset()
        VisualBackend.reset_board_history(self)
        self.locked_rotation = None
        self.continuity.reset()
        self.frozen_revision = None
        self.frozen_progress.reset()
        self.aruco_selection.reset()
        self.aruco_ids, self.aruco_stamp = [], 0.

    def select_visual_target(self, request, response):
        kind, marker_id = request.target_type, request.marker_id
        if not self.can_select_target():
            response.message = '请停止跟踪并等待 Guard 确认停稳'
        elif kind not in ('chessboard', 'aruco') or (kind == 'chessboard' and marker_id != AUTO_ID):
            response.message = '视觉目标类型或编号无效'
        elif kind != 'aruco' and self.visual.get('pose_source') in ('rgb_pnp', 'sim_current'):
            response.message = '单码 PnP 仅支持 ArUco，请停止后用原 RGB-D 入口跟踪棋盘格'
        elif kind == 'aruco' and not self.aruco_options[0]:
            response.message = '请填写视觉任务配置的 aruco.dictionary'
        elif kind == 'aruco' and not AUTO_ID <= marker_id < self.aruco_options[1]:
            response.message = 'ID 超出当前 ArUco 字典范围'
        else:
            self.clear_visual_target()
            self.aruco_selection.requested = marker_id
            if kind != self.target_type:
                self.target_type = kind
                self.board_gid, self.view = None, None
                self.source_ok = self.view_source_ok = self.miss_source_ok = False
                self.subscribe_source()
                if self.preview is not None:
                    self.preview.publish(Image(height=1, width=1, encoding='bgr8', step=3, data=bytes(3)))
            self.reachability = self.reason = '等待新目标'
            self.input_reason = ''
            response.success, response.message = True, '已切换视觉目标'
            self.event('visual_target_selected', response.message)
        return response

    def target_text(self, message):
        return message.replace('棋盘', 'ArUco 码').replace('丢板', '丢码') if self.target_type == 'aruco' else message

    def on_board_miss(self, header):
        if self.target_type == 'chessboard':
            self.on_miss(header)

    def check_source(self):
        board = self.get_publishers_info_by_topic(self.topic)
        reason = ''
        if len(board) != 1:
            reason = f'棋盘来源异常，位姿发布者 {len(board)} 个，期望 1 个'
        elif self.mode == 'real' or self.live_camera:
            joints = self.get_publishers_info_by_topic('/piper_servo/feedback/joint_states')
            expected = 'visual_aruco' if self.target_type == 'aruco' else 'depth_chessboard'
            if board[0].node_name != expected:
                reason = '棋盘来源异常，发布节点为 '+board[0].node_name
            elif not self.live_camera and (len(joints) != 1 or joints[0].node_name != 'agx_arm_ctrl_single_node'):
                reason = '关节反馈来源异常，等待唯一的实机驱动'
        if not reason:
            gid = bytes(board[0].endpoint_gid)
            if self.active and self.board_gid is not None and self.board_gid != gid:
                reason = '棋盘来源异常，位姿发布者已更换，请重新开始'
            self.board_gid = gid
        self.source_ok = not reason
        self.miss_source_ok = False
        self.view_source_ok = False
        if self.source_ok:
            if self.target_type == 'aruco' or self.topic.endswith('/centers'):
                self.miss_source_ok = True  # Each processed frame carries both hits and misses.
            else:
                missing = self.get_publishers_info_by_topic(self.topic + '/not_visible')
                self.miss_source_ok = (len(missing) == 1 and missing[0].node_name == board[0].node_name
                                       and missing[0].node_namespace == board[0].node_namespace)
            projection = self.get_publishers_info_by_topic(self.topic.removesuffix('/centers') + '/camera_info')
            self.view_source_ok = (len(projection) == 1 and projection[0].node_name == board[0].node_name
                                   and projection[0].node_namespace == board[0].node_namespace)
        if not self.source_ok:
            self.input_reason = reason
            if self.active:
                self.stop_tracking(reason)

    def on_camera_info(self, info):
        expected = getattr(self, 'expected_lens', None)
        try:
            if info.header.frame_id != self.inputs.frame:
                if expected is None:
                    return
                raise ValueError('D405 彩色坐标系不匹配')
            if expected is not None:
                check_lens(info, expected)
            self.view = BoardView(info, self.geometry.ec, self.visual)
        except ValueError as exc:
            self.view = None
            if expected is not None and self.active:
                self.stop_tracking(str(exc))

    def fresh(self):
        return (getattr(self, 'pose_retry_until', None) is None and getattr(self, 'pending_visual_hold', None) is None and
                self.source_ok and self.goal is not None and self.miss_stamp <= self.stamp and
                0 <= self.clock_s()-self.stamp <= self.visual['max_age_s'] and
                0 <= time.monotonic()-self.received <= self.visual['max_age_s'])

    def frozen_ready(self):
        # Only processed, advancing negative exposures can authorize the same
        # fixed base_link goal. Silence, a late image or a mechanical hold cannot.
        return (self.frozen_revision is not None and self.frozen_revision == self.revision
                and self.active and self.source_ok and self.miss_source_ok and not self.boundary
                and 0 <= self.clock_s()-self.miss_stamp <= self.visual['max_age_s']
                and 0 <= time.monotonic()-self.miss_received <= self.visual['max_age_s'])

    def observation_deadline(self, stamp, received):
        now = time.monotonic()
        return exposure_monotonic(stamp, received, self.clock_s(), now)+self.visual['max_age_s']

    def on_miss(self, header):
        stamp = header.stamp.sec + header.stamp.nanosec*1e-9
        now = self.clock_s()
        if (not self.source_ok or not self.miss_source_ok or header.frame_id != self.inputs.frame
                or stamp <= max(self.miss_stamp, self.inputs.last_input, self.stamp)
                or not 0 <= now-stamp <= self.visual['max_age_s']):
            return
        if self.inputs.pending is not None:
            # Finish matching the preceding visible exposure to joint feedback.
            # Subsequent blank frames can then freeze that exact pose.
            return
        if self.frozen_revision is not None and not self.frozen_ready():
            self.observation_ready()
        self.miss_stamp, self.miss_received = stamp, time.monotonic()
        VisualBackend.reset_board_history(self)
        self.retreat = 0
        self.reset_feedforward()
        if (self.frozen_revision is None and self.active and self.goal is not None and self.guard_state == 'running'
                and not self.preparing and not self.reopening
                and not self.boundary and not self.ik_wait_reason and not self.input_reason
                and self.inputs.last_input <= self.stamp
                and stamp-self.stamp <= self.visual['tracking_loss_timeout_s']):
            self.frozen_revision = self.revision
            self.frozen_progress.reset()
            self.waiting_frame = False
            self.linear_until = 0.
            self.settle_q = None
            self.event('target_frozen', '棋盘暂不可见，继续前往最后可见目标')

    def revoke_visual_command(self):
        self.brake_sample = None
        self.approach_goal = None
        self.reset_feedforward()
        self.clear_ik_seeds(cancel_pending=True)
        self.first_step = self.approved_target = None
        self.approved_revision = self.valid_revision = -1
        self.valid = False
        self.deadlines.clear()
        self.exposure_stamps.clear()
        self.linear_until = 0.
        self.retreat = 0
        self.reset_controller()
        self.last_command = np.zeros(6)
        self.publish_twist(self.last_command)

    def observation_ready(self):
        """Permission to calculate a nonzero command on this tick."""
        if not self.source_ok:
            raise ValueError(self.input_reason or '棋盘来源异常')
        if getattr(self, 'pending_visual_hold', None) is not None:
            self.finish_visual_hold()
            return False
        if getattr(self, 'pose_retry_until', None) is not None:
            if time.monotonic() >= self.pose_retry_until:
                self.request_visual_hold(DELAY_HOLD)
            return False
        if self.frozen_revision is not None:
            if self.frozen_ready():
                self.waiting_frame = False
                return True
            deadline = self.observation_deadline(self.miss_stamp, self.miss_received)
            if (self.miss_source_ok and self.frozen_revision == self.revision and
                    time.monotonic() < deadline+self.visual['brake_window_s'] and
                    self.clock_s() >= self.miss_stamp):
                self.wait_for_frame()
            else:
                self.enter_boundary(LOST_HOLD)
            return False
        if self.fresh():
            return True
        now, received_now = self.clock_s(), time.monotonic()
        age, silence = now-self.stamp, received_now-self.received
        limit = self.visual['tracking_loss_timeout_s']
        expired = age > limit or silence > limit
        delayed = expired and self.inputs.delayed_stream_alive(self.stamp, now, received_now)
        if min(age, silence) < 0:
            raise ValueError(f'观测时间基准异常：图像年龄 {age*1000:.0f} ms，请等待时钟稳定后重新开始')
        if self.goal is None:
            return False
        if self.brake_weight() > 0.:
            self.wait_for_frame()
            return False
        if not self.waiting_frame or self.brake_sample is not None:
            self.waiting_frame = True
            self.recovery_weight = 0.
            self.revoke_visual_command()
            self.unverified_since = None
        if self.reopening:
            # Cancel an in-flight open on the first stale frame; keep any
            # mechanical retreat direction and obtain a new stop generation.
            self.enter_boundary(self.boundary or LOST_HOLD)
        elif expired and not self.boundary:
            reason = DELAY_HOLD if delayed else LOST_HOLD
            self.enter_boundary(reason)
        elif expired and self.boundary == DELAY_HOLD and not delayed:
            self.boundary = LOST_HOLD
            self.event('target_lost', LOST_HOLD)
        return False

    def wait_for_frame(self):
        if not self.waiting_frame:
            self.controller.pause_updates()
            self.reset_feedforward()
        self.waiting_frame = True

    def on_feedback(self, msg):
        previous = self.feedback.stamp
        super().on_feedback(msg)
        if self.feedback.stamp > previous and not self.feedback.error:
            stamp, q = self.feedback.stamp, self.feedback.q
            if self.mode == 'real' and self.config.get('control', {}).get('joint_command_mode') == 'mit_tracking':
                self.model.observe_mit_zero_start(q, self.guard_state, time.monotonic())
            self.observe_joint_velocity(stamp, q)
            self.inputs.feedback.append((stamp, matrix(self.model.pose(q))))
            if self.inputs.pending:
                self.consume()

    def observe_joint_velocity(self, stamp, q):
        if self.mode == 'real':
            try:
                q = self.model.planning_joints(q, self.config.get('zero_feedback_tolerance', 0.))
            except ValueError:
                self.joint_velocity_anchor = self.measured_joint_motion = None
                return
        anchor = self.joint_velocity_anchor
        if anchor is None or stamp-anchor[0] > self.config['command_timeout']:
            self.joint_velocity_anchor = stamp, q
            self.measured_joint_motion = None
        elif self.mode == 'sim' and isinstance(getattr(self, 'priority', None), VisualQP):
            # The mock JTC samples position knots asynchronously. A 5 ms
            # difference straddling a 10 ms knot is a poor velocity sample.
            # Reserve acceleration over the observation interval, and still
            # budget the independent queued knot in joint_stopping_envelope.
            dt = stamp-anchor[0]
            if dt >= 2.5/self.config['rate']:
                velocity = (q-anchor[1])/dt
                velocity += np.sign(velocity)*(.5*self.config['joint_acceleration']*dt)
                self.measured_joint_motion = velocity, stamp, self.feedback.received
                self.joint_velocity_anchor = stamp, q
        elif stamp-anchor[0] >= .5/self.config['rate']:
            self.measured_joint_motion = (q-anchor[1])/(stamp-anchor[0]), stamp, self.feedback.received
            self.joint_velocity_anchor = stamp, q

    def on_accepted_trajectory(self, msg):
        # Guard derives this velocity from the position-only knots it sent.
        if self.guard_state != 'running' or list(msg.name) != JOINTS:
            return
        stamp = stamp_seconds(msg)
        timeout = self.config['command_timeout']
        if (not -timeout <= self.clock_s()-stamp <= timeout or
                (self.queued_joint_motion is not None and stamp <= self.queued_joint_motion[2])):
            return
        try:
            q = self.model.check_joints(msg.position)
            velocity = vector(msg.velocity, len(JOINTS))
        except ValueError:
            return
        self.queued_joint_motion = q, velocity, stamp, time.monotonic()

    def on_chess_centers(self, msg):
        if self.target_type != 'chessboard' or not self.source_ok or not self.topic.endswith('/centers'):
            return
        if not msg.markers:
            self.on_miss(msg.header)
            return
        self.check_previous_observation()
        try:
            self.inputs.receive_target(msg.header.frame_id, stamp_seconds(msg), camera_target(msg.markers[0]),
                                       self.clock_s(), time.monotonic())
            self.consume()
        except ValueError as exc:
            self.input_reason = str(exc)

    def on_board(self, msg):
        if self.target_type != 'chessboard' or not self.source_ok:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if stamp <= max(self.miss_stamp, self.start_after):
            return
        # A returning packet must not mask a real outage between callbacks.
        self.check_previous_observation()
        try:
            self.inputs.receive(msg, self.clock_s(), time.monotonic())
            self.consume()
        except ValueError as exc:
            self.input_reason = str(exc)
            self.retreat = 0
            if self.frozen_revision is not None:
                self.enter_boundary(DELAY_HOLD)

    def movej_stop_speeds(self):
        """Use fresh Guard knots and measured joint motion, never the unfiltered QP request."""
        if self.guard_state != 'running' or self.guard_info.get('servo_code') != 0:
            return None
        queued, measured = self.fresh_queued_motion(), self.fresh_measured_motion()
        if queued is None or measured is None:
            return None
        now = time.monotonic()
        if max(now-queued[3], now-measured[2]) > self.visual['max_feedback_gap_s']:
            return None
        return float(np.max(abs(queued[1]))), float(np.max(abs(measured[0])))

    def request_visual_hold(self, reason, joint_step=None):
        """Regular MoveJ stops only. Keep Servo and Guard filtering zero jogs until slow."""
        if self.pending_visual_hold is not None:
            return
        if (self.visual.get('movej_candidate') and self.active and self.source_ok and not self.boundary
                and not self.start_pending and not self.reopening and not self.preparing):
            speeds = self.movej_stop_speeds()
            now = time.monotonic()
            remaining = self.visual['tracking_loss_timeout_s'] - max(self.clock_s()-self.stamp, now-self.received)
            if speeds is not None and max(speeds) > .01 and remaining > 0.:
                # Guard's bounded filter keeps its actual velocity AND acceleration.
                # The stop estimate is only a watchdog, not an open-loop trajectory.
                budget = brake_duration(max(speeds), self.config['joint_acceleration'],
                                        self.config['control']['joint_jerk_limit']) + self.visual['brake_window_s']
                self.pending_visual_hold = reason, joint_step, now+min(remaining, budget)
                self.pose_retry_until = self.frozen_revision = self.inputs.pending = None
                self.waiting_frame = True
                self.target = self.preview_q = None
                self.recovery_weight = 0.
                self.revoke_visual_command()
                self.event('movej_decelerating', f'{reason}，保持前减速，参考/实测峰速 {speeds[0]:.3f}/{speeds[1]:.3f} rad/s')
                return
        self.enter_boundary(reason, joint_step=joint_step)

    def finish_visual_hold(self):
        reason, step, deadline = self.pending_visual_hold
        speeds = self.movej_stop_speeds()
        if speeds is None:
            outcome = '速度反馈或 Servo 状态不可用'
        elif speeds[0] <= .01 and speeds[1] <= .03:
            outcome = '参考和实测关节速度已降低'
        elif time.monotonic() >= deadline:
            outcome = '减速等待时间已到'
        else:
            return
        self.event('movej_brake_end', outcome)
        self.enter_boundary(reason, joint_step=step)

    def check_movej_braking(self, q):
        if self.movej_stop_speeds() is None:
            self.enter_boundary(DELAY_HOLD)
            return
        clearance = self.connector_clearance(q)
        if clearance is not None:
            self.connector_gap_mm = float(1000.*clearance.distance)
            queued, measured = self.queued_joint_motion[1], self.measured_joint_motion[0]
            self.clearance_scale = min(clearance.approach_scale(queued, measured, self.config),
                                       clearance.approach_scale(measured, queued, self.config))
            if self.clearance_scale < 1.:
                raise ValueError('减速期间连接件制动余量不足')

    def wait_for_pose(self, stamp):
        """Brake now. More failed frames must never renew the observation deadline."""
        if (not self.visual.get('movej_candidate') or self.guard_state != 'running'
                or self.pose_retry_until is not None or self.waiting_frame or self.boundary
                or self.start_pending or self.preparing or self.reopening or self.ik_wait_reason
                or self.frozen_revision is not None or self.approved_revision == self.nearby_revision
                or not self.fresh() or not self.approval_fresh()):
            return False
        if not 0. < stamp-self.stamp <= 1.5/self.visual['prediction']['camera_hz']:
            return False
        self.pose_retry_until = self.deadlines[self.approved_revision]
        self.input_reason = '位姿无效，减速等待新观测'
        self.inputs.pending = None
        self.waiting_frame = True
        self.target = self.preview_q = None
        self.recovery_weight = 0.
        self.revoke_visual_command()
        self.event('pose_retry', self.input_reason)
        return True

    def on_aruco_frame(self, msg):
        stamp, now = stamp_seconds(msg), self.clock_s()
        if (self.target_type != 'aruco' or not self.source_ok or msg.dictionary != self.aruco_options[0]
                or msg.header.frame_id != self.inputs.frame or stamp <= max(self.aruco_stamp, self.start_after)
                or not 0 <= now-stamp <= self.visual['max_age_s']):
            return
        self.aruco_stamp = stamp
        self.aruco_ids = sorted(set(msg.detected_ids))
        if not self.active and not getattr(self, 'record_trial_observations', False):
            return
        pnp = self.visual.get('pose_source') == 'rgb_pnp'
        markers = {m.id: m for m in msg.markers if msg.detected_ids.count(m.id) == 1
                   and 0 <= m.id < self.aruco_options[1]
                   and (not pnp or len(msg.detected_ids) == len(msg.markers) == 1)}
        if not self.active:
            ids = [i for i in markers if self.aruco_selection.requested in (AUTO_ID, i)]
            if len(ids) != 1:
                return
            if ids[0] != self.trial_preview_id:
                self.geometry.reset()
                self.continuity.reset()
            self.trial_preview_id = ids[0]
            try:
                self.inputs.receive_target(msg.header.frame_id, stamp, camera_target(markers[ids[0]], pnp=pnp),
                                           now, time.monotonic())
                self.consume()
            except ValueError as exc:
                self.input_reason = str(exc)
            return
        self.check_previous_observation()
        if not self.active or self.pending_visual_hold is not None:
            return
        chosen = self.aruco_selection.choose(markers, stamp)
        locked = self.aruco_selection.locked
        if locked is None:
            return
        if chosen is None and getattr(self, 'log', None) is not None:
            cause = ('absent' if locked not in self.aruco_ids else
                     'duplicate' if msg.detected_ids.count(locked) > 1 else 'invalid_pose')
            self.log.write(json.dumps(dict(event='marker_rejected', cause=cause, target_id=int(locked),
                                           source_stamp=stamp, age_s=now-stamp))+'\n')
        if chosen is None and getattr(self, 'pose_retry_until', None) is not None:
            if not msg.detected_ids:
                self.request_visual_hold(DELAY_HOLD)
            elif list(msg.detected_ids) != [locked] or msg.markers:
                self.enter_boundary(DELAY_HOLD)
            return
        if chosen is None and locked not in self.aruco_ids:
            self.on_miss(msg.header)
            return
        if (chosen is None and pnp and self.visual.get('movej_candidate')
                and len(msg.detected_ids) == 1 and not msg.markers and self.wait_for_pose(stamp)):
            return
        try:
            if chosen is None:
                if msg.detected_ids.count(locked) > 1:
                    raise ValueError(f'ArUco ID {locked} 重复，等待唯一目标')
                raise ValueError(f'ArUco ID {locked} 位姿无效')
            target = camera_target(chosen, pnp=pnp)
            self.inputs.receive_target(msg.header.frame_id, stamp, target, now, time.monotonic())
            self.consume()
        except ValueError as exc:
            self.input_reason = str(exc)
            self.retreat = 0
            self.inputs.pending = None
            if self.frozen_revision is not None or (self.goal is not None and
                                                      (pnp or msg.detected_ids.count(locked) > 1)):
                self.enter_boundary(DELAY_HOLD)

    def check_previous_observation(self):
        if self.active and self.goal is not None:
            try:
                self.observation_ready()
            except ValueError as exc:
                self.stop_tracking(str(exc))

    def consume(self):
        try:
            match = self.inputs.match(self.clock_s(), time.monotonic())
            if match is None:
                return
            stamp, received, be, observation, gap = match
            # Apply the same watchdog even if this callback beats the control
            # timer. An identical new pose must not renew an expired IK result.
            self.check_previous_observation()
            if stamp <= max(self.miss_stamp, self.start_after):
                return
            if self.boundary in VISION_HOLDS and stamp-self.stamp > self.visual['tracking_loss_timeout_s']:
                self.geometry.reset()
            if self.live_camera:
                virtual_from_sensor = np.linalg.solve(be @ self.geometry.ec, self.fixed_camera_pose)
                observation = observation.transformed(virtual_from_sensor)
            if getattr(self.continuity, 'metric', None) is not None or getattr(self, 'frame_predictor', None) is not None:
                raw = candidate = self.geometry.measure(be, observation)
            elif self.visual['tracking_mode'] == 'center_only':
                rotation = self.locked_rotation if self.active and self.locked_rotation is not None else be[:3, :3]
                raw = candidate = self.geometry.center_goal(be, observation, rotation)
            else:
                raw, candidate = self.geometry.measure_pair(be, observation, stamp)
        except ValueError as exc:
            self.input_reason = str(exc)
            self.retreat = 0
            if self.frozen_revision is not None:
                self.enter_boundary(DELAY_HOLD)
            return
        self.accept_observation(stamp, received, be, gap, raw, candidate)

    def accept_observation(self, stamp, received, be, gap, raw, candidate):
        if self.pending_visual_hold is not None:
            return
        if self.pose_retry_until is not None and time.monotonic() >= self.pose_retry_until:
            self.request_visual_hold(DELAY_HOLD)
            return
        metric = getattr(self.continuity, 'metric', None)
        frames = getattr(self, 'frame_predictor', None)
        if metric is not None:
            metric.set_speed_scale(self.scale)
        if self.visual.get('depth_trend'):
            previous_plane = self.continuity.goal
            plane_dt = stamp-self.continuity.stamp
        candidate = self.continuity.update(candidate, stamp)
        if candidate is None:
            if frames is not None:
                frames.reset()
            self.input_reason = '等待下一曝光确认中心跳变'
            if getattr(self, 'log', None) is not None:
                self.log.write(json.dumps(dict(event='center_jump_pending', source_stamp=stamp,
                                               raw_center_m=raw.center.tolist()))+'\n')
            return
        if self.active and self.visual['tracking_mode'] == 'center_only' and self.locked_rotation is None:
            self.locked_rotation = be[:3, :3].copy()
        if getattr(self, 'record_trial_observations', False):
            identity = ((self.aruco_selection.locked if self.active else self.trial_preview_id)
                        if self.target_type == 'aruco' else getattr(self, 'trial_identity', 'chessboard'))
            self.log.write(json.dumps(dict(event='trial_observation', stamp=stamp, active=self.active,
                generation=self.generation, **base_observation(identity, stamp, raw.center, raw.normal),
                raw_center_m=raw.center.tolist(), tcp_pose=pose7(be).tolist(), bracket_s=gap,
                reprojection_px=raw.reprojection_px,
                raw_normal=None if raw.normal is None else raw.normal.tolist(),
                filtered_normal=(candidate.normal.tolist() if metric is not None or frames is not None else
                                 None if self.geometry.normal is None else self.geometry.normal.tolist()),
                target_normal=None if candidate.normal is None else candidate.normal.tolist(),
                geometry_target_m=candidate.pose[:3].tolist()))+'\n')
            if not self.active and self.target_type == 'aruco':
                return
        if self.boundary and not self.allows_pending_retreat_target() and self.retreat_stamp != self.stamp:
            self.retreat = 0
        gap_since_exposure = stamp-self.stamp
        previous = self.goal if (self.raw_goal is not None and
                                 0 < gap_since_exposure <= self.visual['tracking_loss_timeout_s']) else None
        still = metric is not None and metric.still
        trend_used = False
        square_fit = self.visual.get('square_motion') and getattr(self.geometry, 'square_resolved', False)
        gate = getattr(self, 'still_board', None)
        if gate is not None and self.active:
            if self.waiting_frame or self.frozen_revision is not None:
                gate.reset()
            trend = getattr(self.geometry, 'trend', None)
            if trend is not None and trend.rates is not None and (
                    trend.confidence > .72 and gate.anchor is None):
                gate.reset()
            if square_fit:
                # Do not hold a noisy depth slope over a coherent RGB tilt.
                gate.reset()
                locked = candidate
            else:
                locked = gate.update(stamp, raw, candidate)
            if gate.anchor is not None:
                if self.visual.get('depth_trend'):
                    locked = approach_locked_plane(previous_plane, locked, plane_dt, self.visual)
                if (self.candidate_boundary(candidate.pose) or self.candidate_boundary(locked.pose)
                        or (self.visual.get('depth_trend') and self.candidate_boundary(gate.anchor.pose))):
                    gate.reset()
                else:
                    still = True
                    candidate = locked
                    # Restart the existing rate limiter at the held pose on release.
                    self.continuity.goal = locked
        center_ff = None
        if (frames is None and not still and self.visual.get('center_alpha_beta') and not self.visual.get('workpoint_feedforward')
                and self.active and self.guard_state == 'running' and not self.boundary
                and not self.start_pending and not self.waiting_frame and self.frozen_revision is None):
            if metric is not None:
                self.workpoint_motion.reset()
                if metric.rates is not None:
                    center_ff, self.workpoint_motion.acceleration, self.workpoint_motion.rotation_motion = (
                        metric.feedforward(self.visual))
            elif getattr(self, 'velocity_servo', False):
                if candidate.switched:
                    self.reset_feedforward()
                measured = raw.center + (candidate.pose[:3]-candidate.center)
                # Offset follows the rate-limited normal. Use this same direction
                # for both the translational arc and the angular reference.
                normal = ((raw.center-measured)/self.visual['distance_m']
                          if candidate.normal is not None else None)
                trend = getattr(self.geometry, 'trend', None)
                if (trend is not None and trend.rates is not None and normal is not None
                        and self.geometry.normal_motion and self.geometry.normal_motion[-1][0] == stamp):
                    self.workpoint_motion.reset()
                    trend_used = True
                    center, speed, accel, slope, bend = trend.rates
                    gain = self.visual['feedforward_gain']
                    center_ff = gain*capped(speed-self.visual['distance_m']*slope,
                                            self.visual['feedforward_max_mps'])
                    acceleration_cap = .15 if square_fit else .09
                    self.workpoint_motion.acceleration = gain*capped(
                        accel-self.visual['distance_m']*bend, acceleration_cap)
                    self.workpoint_motion.rotation_motion = np.array([np.cross(normal, slope), capped(np.cross(normal, bend), .2)])
                    position = candidate.pose[:3]+capped(center-candidate.center, self.visual['stationary_position_m'])
                    if square_fit:
                        still = not np.any(speed) and not np.any(slope)
                elif trend is not None and normal is not None and trend.last is not None and 0 < stamp-trend.last[0] <= .085:
                    # A rejected plane has no new derivative. Decay only the
                    # previous centre rate and never differentiate its tilt.
                    self.workpoint_motion.reset()
                    trend_used = True
                    position = candidate.pose[:3]
                    center_ff = capped(trend.last[2], self.visual['feedforward_max_mps'])*np.exp(-(stamp-trend.last[0])/.07)
                    self.workpoint_motion.acceleration = np.zeros(3)
                    self.workpoint_motion.rotation_motion = np.zeros((2,3))
                else:
                    position, center_ff = self.workpoint_motion.update(
                        stamp, measured, candidate.pose[:3], normal=normal,
                        normal_history=(self.geometry.normal_motion if uses_joint_qp(self.visual)
                                        and normal is not None and self.geometry.normal_motion
                                        and self.geometry.normal_motion[-1][0] == stamp else None))
                pose = candidate.pose.copy()
                pose[:3] = position
                candidate = replace(candidate, pose=pose)
            else:
                center_ff = self.center_velocity.update(stamp, raw.center)
        if previous is not None and self.visual.get('center_alpha_beta'):
            previous = getattr(self, 'measurement_goal', previous)
        # Quantizing a confirmed moving work point into 4 mm steps makes its
        # numerical derivative alternate between a spike and zero. Preserve the
        # deadband at rest and pass the continuous filtered reference in motion.
        moving_center = (getattr(self, 'velocity_servo', False) and center_ff is not None
                         and np.any(center_ff))
        goal = candidate if metric is not None or frames is not None or still or moving_center else stabilize_goal(candidate, previous, self.visual)
        if getattr(self, 'velocity_servo', False):
            unchanged = (previous is not None and np.array_equal(previous.pose, goal.pose)
                         and not self.waiting_frame and self.frozen_revision is None and not self.boundary)
            if not unchanged:
                self.stationary_since = None
            elif self.stationary_since is None:
                self.stationary_since = stamp
        self.measurement_goal = goal
        if center_ff is not None and not getattr(self, 'velocity_servo', False):
            if np.any(center_ff):
                age = np.clip(self.clock_s()-stamp, 0., self.visual['max_age_compensation_s'])
                offset = center_ff*age
                pose = goal.pose.copy()
                pose[:3] += offset
                if not self.candidate_boundary(goal.pose) and not self.candidate_boundary(pose):
                    goal = replace(goal, pose=pose)

        if goal is not candidate and self.candidate_boundary(goal.pose) != self.candidate_boundary(candidate.pose):
            goal = candidate
        reason = self.candidate_boundary(goal.pose)
        following = (self.active and self.guard_state == 'running' and
                     not self.start_pending and not self.boundary and not self.waiting_frame and not reason)
        if following and getattr(self, 'log', None) is not None:
            self.log.write(json.dumps(dict(event='tracking_sample', stamp=stamp, generation=self.generation,
                target_id=self.aruco_selection.locked if self.target_type == 'aruco' else getattr(self, 'trial_identity', 'chessboard'),
                board_still=still, reprojection_px=raw.reprojection_px, raw_center_m=raw.center.tolist(), center_m=goal.center.tolist(),
                target_m=raw.pose[:3].tolist(), control_target_m=goal.pose[:3].tolist(), tcp_m=be[:3, 3].tolist()))+'\n')
        motion = getattr(self, 'corner_motion', None)
        if motion is not None:
            if not following or candidate.switched or raw.normal is None or self.frozen_revision is not None:
                motion.reset()
            else:
                motion.observe(stamp, raw.corners)
        self.raw_goal = raw
        self.stamp, self.received, self.gap = stamp, received, gap
        self.goal, self.measured, self.input_reason = goal, be, ''
        if getattr(self, 'pose_retry_until', None) is not None:
            self.pose_retry_until = None
            self.event('pose_retry_observed', '新观测已到，重新审批')
        self.waiting_frame = False
        if (self.active and not self.boundary and self.frozen_revision is not None
                and gap_since_exposure > self.visual['max_age_s']):
            # Old fixed goal and new visible goal belong to different observation intervals.
            self.enter_boundary(LOST_HOLD)
        if self.frozen_revision is not None:
            # Bridge only the first fresh IK handover to the already verified fixed goal.
            if self.approved_revision == self.frozen_revision and self.approved_target is not None:
                self.deadlines[self.approved_revision] = self.observation_deadline(stamp, received)
            self.frozen_revision = None
            self.frozen_progress.reset()
            self.settle_q = None
            self.event('target_reacquired', '棋盘重新可见，正在验证新目标')
        if goal.switched:
            self.brake_sample = None
            # Carry only the already-authorized translation through the short
            # IK handover. Its original observation deadline cannot be renewed.
            if self.active and self.guard_state == 'running' and self.approval_fresh():
                self.previous_linear = self.last_command[:3].copy()
                self.linear_until = self.deadlines[self.approved_revision]
            self.clear_ik_seeds(cancel_pending=True)
            self.approved_target = None
            self.valid_revision = -1
            self.controller.reset_angular_reference(goal.pose[3:])
        self.update_target(pose_message(goal.pose))
        # A stationary board supplies new evidence for the exact same pose.
        self.last_target_change = received
        self.deadlines[self.revision] = self.observation_deadline(stamp, received)
        self.exposure_stamps[self.revision] = stamp
        if following and isinstance(getattr(self, 'priority', None), VisualQP):
            self.refresh_verified_sample(stamp, received)
        # A coalesced position still has a fresh measured centre. Differentiate
        # consecutive observations before the stationary-position deadband.
        # The work point moves on a 150 mm arc as the board tilts, even when
        # its centre is stationary. Differentiate the continuous geometric goal;
        # use the estimate only with the matching approved target revision.
        workpoint = self.visual.get('workpoint_feedforward', False) and self.visual['tracking_mode'] == 'normal_align'
        if frames is not None and following and not goal.switched and not still:
            frames.remember(self.revision, stamp, goal)
        elif still:
            # Clear all old motion estimates, preserving live corner forecasts.
            self.reset_feedforward(keep_view=True)
        elif workpoint and following and candidate.workpoint_velocity is not None and not goal.switched:
            gain = self.visual['feedforward_gain']
            velocity = capped(candidate.workpoint_velocity, self.visual['feedforward_max_mps'])
            if np.linalg.norm(velocity) < self.visual['feedforward_deadband_mps']:
                velocity = np.zeros(3)
            self.feedforward_samples[self.revision] = gain*velocity
            angular = capped(candidate.angular_velocity, np.deg2rad(self.visual['normal_goal_rate_deg_s']))
            self.angular_feedforward_samples[self.revision] = gain*angular
        elif center_ff is not None and following:
            self.feedforward_samples[self.revision] = center_ff
            if getattr(self, 'velocity_servo', False):
                self.acceleration_samples[self.revision] = self.workpoint_motion.acceleration.copy()
                if metric is not None:
                    if self.visual.get('sim_motion_preview'):
                        self.motion_previews[self.revision] = MotionPreview.fit(metric.samples, metric.distance)
                    self.jerk_samples[self.revision] = (None if metric.jerk is None else
                                                        self.visual['feedforward_gain']*metric.jerk)
                if self.workpoint_motion.rotation_motion is not None:
                    self.angular_feedforward_samples[self.revision] = self.workpoint_motion.rotation_motion.copy()
                    if trend_used:
                        self.trend_revisions.add(self.revision)
                if self.visual.get('adaptive_timing'):
                    self.trim_samples[self.revision] = self.workpoint_motion.align(goal.pose[:3]-be[:3, 3], center_ff)
        elif not self.visual.get('center_alpha_beta') and not workpoint and following and (self.visual['tracking_mode'] == 'center_only' or goal is candidate):
            self.feedforward_samples[self.revision] = self.center_velocity.update(stamp, candidate.center)
        else:
            self.reset_feedforward()
        for rev in list(self.deadlines):
            if rev < self.revision-64:
                del self.deadlines[rev]
                self.exposure_stamps.pop(rev, None)
                self.feedforward_samples.pop(rev, None)
                self.angular_feedforward_samples.pop(rev, None)
                self.trend_revisions.discard(rev)
                self.acceleration_samples.pop(rev, None)
                if hasattr(self, 'jerk_samples'):
                    self.jerk_samples.pop(rev, None)
                    self.motion_previews.pop(rev, None)
                self.trim_samples.pop(rev, None)
        if self.ik_wait_reason:
            # A new exposure may have exactly the same numeric TCP target.
            self.valid_revision = -1
        if self.pending is None and self.valid_revision != self.revision:
            self.validation_tick()
        self.count_retreat_frame()

    def refresh_verified_sample(self, stamp, received):
        """Re-date evidence for exactly the same fully approved live target, never an IK step."""
        if (not self.valid or self.approved_revision != self.revision or self.valid_revision != self.revision
                or self.approved_target is None or self.nearby_revision == self.revision
                or self.frozen_revision is not None or self.ik_wait_reason or self.boundary
                or self.waiting_frame or not self.active or self.guard_state != 'running'
                or self.approval_exposure is None or stamp <= self.approval_exposure
                or not np.allclose(self.target, self.approved_target, rtol=0., atol=1e-9)):
            return
        now = time.monotonic()
        ros_now = self.clock_s()
        age = ros_now-stamp
        if (not 0. <= age < self.visual['max_age_s'] or not self.fresh()
                or not self.approval_fresh() or not self.approved_target_time <= received <= now):
            return
        self.approved_sample_time = exposure_monotonic(stamp, received, ros_now, now)
        self.approved_target_time = received
        self.approval_time = now
        self.approval_exposure = stamp

    def update_target(self, pose, *, sample_time=None):
        if self.nearby_revision == self.revision and self.approved_target is not None:
            self.target = None  # A new exposure cannot renew the partial target's deadline.
        super().update_target(pose, sample_time=sample_time)

    def allows_pending_retreat_target(self):
        return self.boundary in VISION_HOLDS or self.boundary.startswith(('J', NATIVE_BOUND))

    def count_retreat_frame(self):
        if (not self.boundary or self.reopening or not (self.confirmed() or self.preparing_closed())
                or not self.approval_fresh()):
            return
        stamp = self.stamp
        if self.revision != self.approved_revision:
            if not self.allows_pending_retreat_target():
                return
            # IK can finish one exposure behind a moving board. Count only the
            # exposure that actually passed, even when a newer one is pending.
            stamp = self.exposure_stamps.get(self.approved_revision, 0.)
        if stamp <= self.retreat_stamp:
            return
        if self.allows_pending_retreat_target() and stamp - self.retreat_stamp > self.visual['max_age_s']:
            self.retreat = 0
        self.retreat_stamp = stamp
        moved = ((self.boundary in VISION_HOLDS and
                  (self.boundary != IK_HOLD or self.approved_revision != self.nearby_revision)) or
                 np.linalg.norm(self.goal.center-self.hold_origin[0]) > .0005 or
                 (self.goal.normal is not None and self.hold_origin[1] is not None and
                  np.linalg.norm(self.goal.normal-self.hold_origin[1]) > .002))
        if self.boundary == WRIST_HOLD:
            # Never let an unapproved frame reopen a previous stalled pose.
            moved = self.wrist_goal_changed(self.goal.pose)
            if self.revision != self.approved_revision:
                approved = self.last_visual_reference
                moved = (moved and approved is not None and approved[0] == stamp
                         and self.wrist_goal_changed(approved[1]))
        try:
            q, actual = self.actual()
            feasible = moved and (self.boundary in VISION_HOLDS or
                                  self.retreat_step_ok(q, actual, self.start_step(q, actual)))
        except ValueError:
            feasible = False
        self.retreat = self.retreat+1 if feasible else 0

    def align(self):
        # The first camera observation owns the target. FK alone cannot create one.
        pass

    def disabled(self, request, response):
        response.success, response.message = False, '当前由棋盘提供目标，请使用视觉跟踪开始或停止'
        return response

    home_service = plan_service = execute_service = mode_service = disabled

    def start_issue(self):
        if getattr(self, 'expected_lens', None) is not None and (self.view is None or not self.view_source_ok):
            return '等待与手眼标定一致且来源唯一的 D405 内参'
        if self.guard_info and self.guard_state == 'fault':
            return f'Guard 故障：{self.guard_reason}'
        if getattr(self, 'mode', None) == 'real':
            offset = clock_offset()
            if offset is None:
                return '等待稳定时钟采样'
            if getattr(self, 'clock_baseline', None) is None:
                self.clock_baseline = offset
            shift = offset-self.clock_baseline
            if abs(shift) >= .1:
                self.clock_issue = f'系统时间跳变 {shift*1000:+.1f} ms，请排查校时后重启任务'
            if getattr(self, 'clock_issue', ''):
                return self.clock_issue
        if not self.source_ok:
            return self.input_reason or '等待视觉位姿来源'
        if self.live_camera and (self.last_preview_received is None or time.monotonic()-self.last_preview_received > 1.):
            return '等待真实 D405 图像'
        if not self.guard_info:
            return '等待 Guard 状态'
        if not self.vision_gate.service_is_ready():
            return 'Guard 运动许可服务尚未就绪'
        return ''

    def start(self, request, response):
        self.check_source()
        issue = '已在跟踪' if self.active else self.start_issue()
        if issue:
            response.success, response.message = False, issue
            self.event('start_rejected', issue)
            return response
        self.clear_visual_target()
        response = super().start(request, response)
        if not response.success:
            self.event('start_rejected', response.message)
        return response

    def begin_tracking(self):
        if not self.active or self.boundary or self.preparing or self.reopening:
            return
        self.start_pending = True
        if not self.fresh() or not self.approval_fresh():
            self.reason = '等待新鲜棋盘目标通过验证'
            return
        q, actual = self.actual()
        velocity = self.start_step(q, actual)
        reason = self.blocked(q, velocity)
        if reason:
            self.enter_boundary(reason, joint_step=(q, velocity))
            return
        self.generation = self.guard_info['stop_generation']
        self.preparing = True
        self.reason = '正在准备视觉跟踪'
        self.request_motion(True)

    def stop_tracking(self, reason):
        self.pending_visual_hold = None
        self.pose_retry_until = None
        self.stationary_since = None
        self.resting = False
        self.last_visual_reference = None
        self.approved_sample_time = None
        if hasattr(self, 'aruco_selection'):
            self.aruco_selection.reset()
            if self.guard_info and self.gate.service_is_ready():
                self.selection_stop_generation = max(
                    self.selection_stop_generation, self.guard_info.get('stop_generation', 0)+1)
        self.frozen_revision = None
        self.frozen_progress.reset()
        self.brake_sample = None
        self.queued_joint_motion = None
        self.joint_brake_reason = ''
        self.reset_feedforward()
        self.waiting_frame = False
        self.ik_wait_reason = ''
        self.approach_goal = None
        self.boundary, self.preparing, self.reopening, self.retreat = '', False, False, 0
        self.first_step = self.motion_future = None
        self.geometry.reset()
        VisualBackend.reset_board_history(self)
        self.locked_rotation = None
        self.continuity.reset()
        self.inputs.pending = None
        self.raw_goal = self.goal = self.target = None
        self.linear_until = 0.
        self.last_command = np.zeros(6)
        self.deadlines.clear()
        self.exposure_stamps.clear()
        self.unverified_since = None
        super().stop_tracking(reason)
        self.event('stop', reason)

    def event(self, event, reason, joint_step=None):
        now = self.clock_s()
        step = {} if joint_step is None else dict(measured_joints_rad=joint_step[0].tolist(),
            requested_joint_speed_rad_s=joint_step[1].tolist())
        if reason.startswith(NATIVE_BOUND):
            step['servo_reference_rad'] = self.guard_info.get('joint_bound_reference_rad')
        elif event in ('frozen_target_stalled', 'target_ik_hold') and joint_step is not None:
            dp, dr = pose_error(self.goal.pose, self.model.pose(joint_step[0]))
            step.update(position_error_mm=float(np.linalg.norm(dp)*1000.),
                        orientation_error_deg=float(np.rad2deg(np.linalg.norm(dr))),
                        joint_constraint_scale=self.joint_constraint_scale)
        reason = self.target_text(reason)
        target_id = self.aruco_selection.locked if self.target_type == 'aruco' else None
        self.log.write(json.dumps(dict(event=event, reason=reason, stamp=now,
            visual_target_type=self.target_type, visual_locked_id=target_id,
            source_stamp=self.stamp, age_s=now-self.stamp if self.stamp else None,
            receive_age_s=time.monotonic()-self.received if self.received else None,
            input_detail=self.input_reason, source_ok=self.source_ok, bracket_s=self.gap,
            guard=self.guard_state, guard_generation=self.guard_info.get('stop_generation'),
            servo_code=self.guard_info.get('servo_code'), stop_servo_code=self.guard_info.get('stop_servo_code'),
            generation=self.generation, epoch=self.joint_epoch, **step), ensure_ascii=False)+'\n')
        self.get_logger().info(reason)

    def request_motion(self, enable, *, prepared_epoch=None, valid_until=0., checked_joints=None):
        if not self.vision_gate.service_is_ready():
            self.stop_tracking('视觉 Guard 服务中断')
            return
        generation = self.generation if enable else self.guard_info['stop_generation']
        request = VisionMotion.Request(enable=enable, stop_generation=generation)
        if prepared_epoch is not None:
            request.commit = True
            request.preparation_epoch = prepared_epoch
            request.valid_until = valid_until
            request.checked_joints = checked_joints.tolist()
        self.motion_future = self.vision_gate.call_async(request)
        self.motion_requested = time.monotonic()
        self.motion_future.add_done_callback(lambda f: self.motion_done(f, enable))
        if getattr(self, 'record_trial_observations', False):
            def log_permit(future):
                error = future.exception()
                self.log.write(json.dumps(dict(event='vision_motion', stamp=self.clock_s(),
                    generation=generation, epoch=prepared_epoch, enable=enable,
                    commit=request.commit, success=not error and future.result().success))+'\n')
            self.motion_future.add_done_callback(log_permit)

    def motion_done(self, future, enable):
        if future is not self.motion_future:
            return
        self.motion_future = None
        try:
            result = future.result()
            if not result.success:
                if enable and result.retry:
                    self.reopening = False
                    if not self.preparing_closed():
                        self.preparing, self.retreat = False, 0
                    return
                self.stop_tracking('运动许可请求失败 ' + result.message)
        except Exception as exc:
            self.stop_tracking(f'运动许可服务异常 {exc}')

    def on_guard(self, msg):
        data = json.loads(msg.data)
        self.guard_received = time.monotonic()
        if (getattr(self, 'record_trial_observations', False) and not getattr(self, 'recorded_guard_config', False)
                and 'visual_mode' in data):
            path = self.log_dir/'configuration.json'
            snapshot = json.loads(path.read_text())
            snapshot.update(guard_visual_mode=data['visual_mode'], guard_mode=data['mode'],
                            control=self.config['control'], speed_scale=self.scale,
                            effector_type=self.config.get('effector_type'), endpoint_topic=self.endpoint_topic)
            path.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2))
            self.recorded_guard_config = True
        previous = self.guard_state
        if data['state'] != previous or data.get('stop_generation') != self.guard_info.get('stop_generation'):
            self.queued_joint_motion = None
        self.guard_info = data
        self.servo_code = data.get('servo_code')
        self.guard_state, self.guard_reason = data['state'], data['reason']
        if not self.active:
            return
        if self.guard_state == 'fault' or (self.guard_state == 'idle' and previous != 'idle'):
            self.stop_tracking(self.guard_reason)
        elif self.guard_state == 'paused' and (previous != 'paused' or self.generation != data['stop_generation']):
            if data['pause_cause'] != 'joint_bound' or self.goal is None:
                self.stop_tracking(self.guard_reason)
                return
            try:
                q, actual = self.actual()
            except ValueError as exc:
                self.stop_tracking(str(exc))
                return
            # MoveIt checks its next joint state. Its status message carries
            # no joint index; the measured arm may still be well inside limits.
            ref = data.get('joint_bound_reference_rad')
            lower, upper = self.model.lower, self.model.upper
            margin = self.config['joint_margin']
            faces = joint_boundary(q, lower, upper, margin, self.last_joint_speed).split('、')
            if ref is not None:
                ref = np.asarray(ref, dtype=float)
                if ref.shape == (6,) and np.isfinite(ref).all():
                    one_step = joint_speed_limits(self.config)/self.config['rate']
                    direction = np.where(abs(ref-q) > .001, ref-q, self.last_joint_speed)
                    faces += joint_boundary(ref, lower, upper, margin + one_step, direction).split('、')
            detail = '、'.join(dict.fromkeys(f for f in faces if f))
            reason = (NATIVE_BOUND + ' ' + detail) if detail else NATIVE_BOUND
            if not detail:
                # Recover only on a board reversal AND a verified first step
                # opposing the approach. Moving the board farther cannot reopen.
                pose = self.goal.pose.copy()
                approach = self.last_command.copy()
                if np.linalg.norm(approach) <= 1e-8:
                    approach = np.concatenate(pose_error(pose, actual))
                self.bound_approach = (pose, approach)
            self.enter_boundary(reason, already_closed=True, joint_step=(q, self.last_joint_speed))
        elif self.guard_state == 'holding':
            if self.preparing and data['stop_generation'] != self.generation:
                self.enter_boundary(self.boundary or LOST_HOLD, already_closed=True)
            elif self.boundary and not self.reopening and self.motion_future is None:
                # A repeated close may have acknowledged a stop already underway.
                self.generation = data['stop_generation']
        elif self.guard_state == 'running' and previous != 'running':
            self.brake_sample = None
            self.reset_controller()

    def confirmed(self):
        g = self.guard_info
        return (self.motion_future is None and self.guard_state in ('holding', 'paused') and
                g.get('stop_generation') == self.generation and g.get('stop_settled') and
                g.get('gate_closed') and g.get('stop_confirmed'))

    def preparing_closed(self):
        return (self.preparing and self.guard_state in GUARD_PREPARING and
                self.guard_info.get('stop_generation') == self.generation and self.guard_info.get('gate_closed'))

    def enter_boundary(self, reason, already_closed=False, joint_step=None):
        self.pending_visual_hold = None
        self.pose_retry_until = None
        metric = getattr(getattr(self, 'continuity', None), 'metric', None)
        if metric is not None:
            metric.reset()
        self.frozen_revision = None
        self.frozen_progress.reset()
        if getattr(self, 'wrist_progress', None) is not None:
            self.wrist_progress.reset()
        self.approach_goal = None
        self.brake_sample = None
        self.reset_feedforward()
        self.retreat = 0
        self.first_step = None
        holding = self.boundary and not self.preparing and not self.reopening and not already_closed
        # A mechanical limit supersedes a camera hold. Its existing close
        # request and generation still own the stop acknowledgement.
        upgrading = holding and self.boundary in VISION_HOLDS and reason not in VISION_HOLDS
        if holding and not upgrading:
            return
        first = not self.boundary
        self.last_visual_reference = None
        changed = reason != self.boundary
        self.boundary, self.preparing, self.reopening = reason, False, False
        self.retreat_stamp = self.stamp
        self.linear_until = 0.
        self.hold_origin = (self.goal.center.copy(), self.goal.normal)
        if reason == WRIST_HOLD:
            self.wrist_hold_pose = self.goal.pose.copy()
        self.retreat_axes = []
        if already_closed or reason.startswith(('J', 'Servo 关节边界')):
            for i in range(len(JOINTS)):
                for name, inward in (('下限', 1), ('上限', -1)):
                    if f'J{i+1} {name}' in reason:
                        self.retreat_axes.append((i, inward))
        self.unverified_since = None
        if not upgrading:
            self.generation = self.guard_info['stop_generation'] + (0 if already_closed else 1)
            self.motion_future = None
        self.start_pending = False
        self.clear_ik_seeds(cancel_pending=True)
        self.approved_target = self.preview_q = None
        self.valid, self.valid_revision = False, -1
        self.reset_controller()
        self.last_command = np.zeros(6)
        self.publish_twist(self.last_command)
        if first or upgrading or (already_closed and changed):
            event = {DELAY_HOLD: 'delayed_input_hold', LOST_HOLD: 'target_lost',
                     ARRIVED_HOLD: 'frozen_target_reached',
                     NEARBY_HOLD: 'frozen_nearby_reached', STALLED_HOLD: 'frozen_target_stalled',
                     IK_HOLD: 'target_ik_hold', WRIST_HOLD: 'wrist_alignment_stalled'}.get(reason, 'boundary_entered')
            self.event(event, reason, joint_step)
        if not already_closed and not upgrading:
            self.request_motion(False)

    def reject(self, reason):
        retry_reason = ''
        waiting_to_start = False
        if reason == '目标不可达或碰撞' and self.ik_context is not None:
            code = self.ik_context.get('ik_failure_code')
            if code in (MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.TIMED_OUT):
                retry_reason = f'逆解未找到可用解（MoveIt {code}）'
                waiting_to_start = (code == MoveItErrorCodes.NO_IK_SOLUTION and self.active
                                    and self.start_pending and self.guard_state == 'idle')
        elif reason.startswith('分段逆解需要切换关节分支') and self.active:
            self.enter_boundary(IK_HOLD)
            return
        elif reason == '逆解检查超时':
            retry_reason = reason
        elif reason.startswith('目标处于关节限位保护区'):
            retry_reason = reason
        if retry_reason:
            self.wait_for_ik(retry_reason, waiting_to_start=waiting_to_start)
            return
        self.ik_wait_reason = ''
        self.valid, self.valid_revision = False, self.revision
        self.approved_target = self.preview_q = None
        self.reachability = reason
        self.clear_ik_seeds(cancel_pending=True)
        if self.active:
            self.stop_tracking(reason)

    def wait_for_ik(self, reason, *, waiting_to_start=False, keep_checkpoint=False):
        if keep_checkpoint:
            # A new rejection never extends the previous approval's exposure deadline.
            self.clear_ik_seeds(cancel_pending=True)
            self.brake_sample = None
            self.linear_until = 0.
            self.reset_feedforward()
        else:
            self.revoke_visual_command()
        self.valid, self.valid_revision = False, self.revision
        detail = (reason + '，请将棋盘移回可达位置' if waiting_to_start else reason + '，等待新帧验证')
        self.reachability = ('等待棋盘移回可达位置' if waiting_to_start else '正在验证可行接近点')
        if self.reopening:
            self.enter_boundary(self.boundary or IK_HOLD)
        if self.active and not self.ik_wait_reason:
            self.event('ik_wait', detail)
        self.ik_wait_reason = detail
        if waiting_to_start or (self.active and self.unverified_since is None):
            self.unverified_since = time.monotonic()

    def handle_ik_failure(self, reason, revision):
        context = self.ik_context
        if context is None or not self.active or self.frozen_revision is not None:
            return False
        if reason == '目标不可达或碰撞' and context.get('ik_failure_code') in (
                MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.TIMED_OUT):
            reason = f'逆解未找到可用解（MoveIt {context["ik_failure_code"]}）'
        elif not reason.startswith(('目标处于关节限位保护区', '关节角超出模型限位', '分段逆解需要切换关节分支')):
            return False

        if self.ik_best_q is not None:
            return False  # Preview already found a complete admissible target.
        if revision != self.revision:
            # A rejection of an older exposure may not close the current session.
            self.clear_ik_seeds(cancel_pending=True)
            return True
        if self.try_nearby_pose(context, reason):
            return True
        if 'nearby_poses' not in context and self.ik_seed_index < len(self.ik_seeds):
            return False  # The standard seed search may still find a full solution.
        self.wait_for_ik(context.get('full_failure', reason),
                         waiting_to_start=self.start_pending and self.guard_state == 'idle',
                         keep_checkpoint=(not self.reopening and self.approved_target is not None and
                                          self.approved_revision != revision and self.approval_fresh()))
        return True

    def can_approach(self):
        if not self.active or self.reopening or not self.fresh() or self.frozen_revision is not None:
            return False
        if self.boundary:
            return self.boundary in VISION_HOLDS and (self.confirmed() or self.preparing_closed())
        return self.guard_state == 'running' or self.start_pending

    def try_nearby_pose(self, context, reason):
        if (not self.can_approach() or context.get('target') is None or
                context['vision_deadline']-time.monotonic() < .020):
            return False
        try:
            q, actual = self.actual()
            seed = self.model.planning_joints(q, zero_tolerance=self.config.get('zero_feedback_tolerance', 0.)
                                              if self.mode == 'real' else 0.)
        except ValueError:
            return False
        candidates = context.get('nearby_poses')
        if candidates is None:
            cfg = self.config['control']
            candidates = nearby_poses(
                context['target'], actual, self.visual['distance_m'], cfg['position_tolerance'],
                cfg['orientation_tolerance'], boundary=self.candidate_boundary,
                fixed_rotation=self.visual['tracking_mode'] == 'center_only')
        alternative = next(candidates, None)
        if alternative is None:
            return False
        motion, target = alternative
        context['nearby_poses'] = candidates
        # All retries for this exposure share the same camera-derived reference.
        context.setdefault('visual_reference', context['target'])
        context.setdefault('full_failure', reason)
        context.update(target=target, nearby_motion=motion, max_joint_step=np.deg2rad(25.))
        self.ik_context = context
        self.ik_seed_revision = context['revision']
        self.ik_seed_index, self.ik_seeds = 0, [seed]
        self.ik_reference, self.ik_collect_all = seed, False
        try:
            Backend.submit_ik_seed(self)
        except (ValueError, RuntimeError) as exc:
            self.stop_tracking(f'分段逆解请求失败：{exc}')
            return True
        return self.pending is not None

    def candidate_boundary(self, pose):
        return workspace_reason(pose[:3], self.visual, self.model.radius) or self.reach.reason(pose)

    def validation_tick(self):
        if self.target is None or not (self.fresh() or self.frozen_ready()):
            return
        reason = self.candidate_boundary(self.target)
        if reason and self.pending is None:
            if not self.active:
                self.reachability = '开启跟踪后检查可行接近点'
            elif self.valid_revision != self.revision and self.ik.service_is_ready() and self.can_approach():
                context = dict(target=self.target.copy(), target_time=self.last_target_change,
                               revision=self.revision, epoch=self.joint_epoch, source_stamp=self.stamp,
                               vision_deadline=self.deadlines.get(self.revision, 0.))
                if not self.try_nearby_pose(context, reason):
                    self.wait_for_ik('等待可行接近点',
                                     keep_checkpoint=self.approved_revision != self.revision and self.approval_fresh())
            return
        super().validation_tick()
        if self.ik_context is not None:
            self.ik_context.setdefault('source_stamp', self.exposure_stamps.get(self.ik_context['revision']))
            self.ik_context.setdefault('vision_deadline', self.deadlines.get(self.ik_context['revision'], 0.))

    def ik_done(self, future, revision):
        if future is not self.pending or future.cancelled():
            return
        fixed = self.frozen_ready()
        if ((fixed and revision != self.frozen_revision) or
                (not fixed and (not self.fresh() or
                                time.monotonic() > (self.ik_context or {}).get('vision_deadline', 0.)))):
            self.clear_ik_seeds(cancel_pending=True)
            return
        try:
            code = future.result().error_code.val
        except Exception as exc:
            self.reject(f'MoveIt 逆解服务异常：{exc}')
            return
        if code not in (MoveItErrorCodes.SUCCESS, MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.TIMED_OUT):
            reason = ('碰撞' if code in (MoveItErrorCodes.START_STATE_IN_COLLISION,
                                       MoveItErrorCodes.GOAL_IN_COLLISION) else '逆解检查失败')
            self.reject(f'MoveIt {reason}（状态码 {code}）')
            return
        self.ik_context['ik_failure_code'] = code
        checked = self.ik_context
        previous_approval = self.approved_target
        super().ik_done(future, revision)
        if self.approved_target is not previous_approval and self.approval_fresh():
            stamp = checked.get('source_stamp')
            if self.active and stamp is not None:
                reference = checked.get('visual_reference', self.approved_target)
                prior = getattr(self, 'last_visual_reference', None)
                if prior is not None and stamp > prior[0]:
                    reason = approved_step_jump(prior[1], reference, stamp-prior[0], self.visual)
                    if reason and self.boundary in VISION_HOLDS:
                        self.retreat = 0
                        if self.preparing or self.reopening:
                            self.enter_boundary(self.boundary)
                            return
                    elif reason and self.guard_state == 'running' and not self.boundary:
                        jump = dict(event='workpoint_jump', revision=revision, source_stamp=stamp,
                                    previous_source_stamp=prior[0], previous_visual_pose=prior[1].tolist(),
                                    visual_pose=reference.tolist(), approved_pose=self.approved_target.tolist(),
                                    previous_approach=self.nearby_motion, approach=checked.get('nearby_motion', ''),
                                    full_failure=checked.get('full_failure', ''), reason=reason)
                        self.stop_tracking(reason)
                        self.log.write(json.dumps(jump, ensure_ascii=False)+'\n')
                        return
                if prior is None or stamp > prior[0]:
                    self.last_visual_reference = stamp, reference.copy()
            if getattr(self, 'record_trial_observations', False):
                self.log.write(json.dumps(dict(event='target_approved', stamp=self.clock_s(), revision=revision,
                    approach=checked.get('nearby_motion', ''), full_failure=checked.get('full_failure', ''),
                    source_stamp=checked.get('source_stamp'), generation=self.generation))+'\n')
            self.approval_time = time.monotonic()
            self.approval_exposure = checked.get('source_stamp', self.exposure_stamps.get(revision))
            if getattr(self, 'velocity_servo', False) and self.approval_exposure is not None:
                # Keep receipt time for IK latency diagnostics. Convert exposure
                # age into the controller clock only once for this approved pose.
                self.approved_sample_time = exposure_monotonic(
                    self.approval_exposure, self.approved_target_time, self.clock_s(), self.approval_time,
                    self.deadlines[revision]-self.visual['max_age_s'])
            motion = checked.get('nearby_motion', '')
            self.nearby_reason = checked.get('full_failure', '') if motion else ''
            # The first complete target after a local step seeds the velocity estimator.
            # The displacement from a local step to that target is not board motion.
            if self.nearby_motion and not motion:
                self.feedforward_restart_revision = revision
            self.nearby_revision, self.nearby_motion = (revision if motion else -1), motion
            if motion:
                if getattr(self, 'frame_predictor', None) is not None:
                    self.frame_predictor.reset()
                self.reachability = '接近点已验证'
            else:
                self.approach_goal = None
            self.ik_wait_reason = ''
            self.unverified_since = None
            if not self.active and self.approved_revision == self.revision:
                try:
                    q, actual = self.actual()
                    reason = self.blocked(q, self.start_step(q, actual))
                    if reason:
                        self.reachability = f'目标可达 · 当前起步方向受限 {reason}'
                except ValueError as exc:
                    self.reachability = str(exc)
        self.count_retreat_frame()

    def approval_fresh(self):
        if self.frozen_revision is not None:
            return self.frozen_ready() and self.approved_target is not None and self.approved_revision == self.frozen_revision
        return self.approved_target is not None and time.monotonic() <= self.deadlines.get(self.approved_revision, 0.)

    def start_step(self, q, actual, target=None):
        # Guard resets the live controller on entering running. Preview precisely
        # its first output without advancing its integral, timing or observer.
        controller = (CartesianController if getattr(self, 'velocity_servo', False) else DirectPBVS)(self.config['control'])
        twist = controller.update(self.approved_target if target is None else target, actual, time.monotonic(),
                                  self.approved_target_time, self.scale, feedforward_active=False)
        return self.joint_velocity(q, self.shape_view(actual, twist))

    def reset_feedforward(self, *, keep_view=False):
        if getattr(self, 'frame_predictor', None) is not None:
            self.frame_predictor.reset()
        if not keep_view and getattr(self, 'corner_motion', None) is not None:
            self.corner_motion.reset()
        self.center_velocity.reset()
        if hasattr(self, 'workpoint_motion'):
            self.workpoint_motion.reset()
            self.acceleration_samples.clear()
            self.trim_samples.clear()
        if hasattr(self, 'angular_feedforward_samples'):
            self.angular_feedforward_samples.clear()
        if hasattr(self, 'trend_revisions'):
            self.trend_revisions.clear()
        if hasattr(self, 'jerk_samples'):
            self.jerk_samples.clear()
            self.motion_previews.clear()
        self.feedforward_samples.clear()
        self.linear_feedforward[:] = 0.

    def control_twist(self, actual):
        angular = None
        self.linear_feedforward[:] = 0.
        if (not getattr(self, 'velocity_servo', False) and not getattr(self, 'trial_zero_feedforward', False) and not self.boundary
                and self.frozen_revision is None and self.fresh() and self.approved_revision != self.nearby_revision):
            estimate = self.feedforward_samples.get(self.approved_revision)
            stamp = self.exposure_stamps.get(self.approved_revision, 0.)
            if estimate is not None and 0. <= self.clock_s()-stamp <= self.visual['max_age_s']:
                error = self.approved_target[:3]-actual[:3]
                self.linear_feedforward[:] = position_feedforward(
                    estimate, error, self.visual['feedforward_position_band_m'])
                if self.visual.get('workpoint_feedforward'):
                    angular = self.angular_feedforward_samples.get(self.approved_revision)
                    if angular is not None:
                        self.linear_feedforward[:] = estimate
        if getattr(self, 'velocity_servo', False):
            live = (not self.boundary and self.frozen_revision is None
                      and self.fresh() and self.approval_fresh() and self.approved_revision != self.nearby_revision)
            sample = self.approved_sample_time if self.approved_sample_time is not None else self.approved_target_time
            moving = (live and self.approved_revision != self.feedforward_restart_revision
                      and not getattr(self, 'trial_zero_feedforward', False))
            self.feedforward_state = ('boundary' if self.boundary else 'frozen' if self.frozen_revision is not None
                                      else 'nearby' if self.approved_revision == self.nearby_revision
                                      else 'stale' if not live else 'restart' if not moving else 'tracking')
            stable = (live and self.stationary_since is not None and self.approved_revision == self.revision
                      and self.stamp-self.stationary_since >= self.config['hold_settle_time'])
            if stable:
                dp, dr = pose_error(self.approved_target, actual)
                if isinstance(getattr(self, 'priority', None), VisualQP) and self.goal.normal is not None:
                    dr = normal_error(self.approved_target, actual)
                # Enter at the normal hold tolerance; leave promptly on new
                # target evidence or measured travel outside the noise band.
                distance = self.config['hold_position_tolerance']
                if self.resting:
                    distance = max(distance, self.visual['stationary_position_m'])
                if np.linalg.norm(dp) <= distance and np.linalg.norm(dr) <= self.config['hold_orientation_tolerance']:
                    if not self.resting:
                        self.controller.reset()
                    self.resting = True
                    if isinstance(getattr(self, 'priority', None), VisualQP) and self.guard_state == 'running':
                        # Count fresh, verified stationary ticks in the same
                        # recovery ramp. Otherwise a long valid hold followed by
                        # a new motion multiplies the QP startup slew twice.
                        self.advance_recovery()
                    self.feedforward_state = 'stationary_hold'
                    return np.zeros(6)
            self.resting = False
            velocity = acceleration = None
            if moving and self.visual.get('center_alpha_beta') and not self.visual.get('workpoint_feedforward'):
                velocity = self.feedforward_samples.get(self.approved_revision)
                acceleration = self.acceleration_samples.get(self.approved_revision)
                if self.config.get('control', {}).get('adaptive_estimator') and self.goal.normal is not None:
                    angular = self.angular_feedforward_samples.get(self.approved_revision)
            feedback_age = 0.
            if self.config.get('control', {}).get('tracking_response_s'):
                feedback_age = max(0., self.clock_s()-self.feedback.stamp)
            options = {}
            if isinstance(self.controller, ExposureController) and isinstance(getattr(self, 'priority', None), VisualQP):
                if moving and velocity is not None and hasattr(self, 'jerk_samples'):
                    if self.visual.get('sim_motion_preview'):
                        options['motion_preview'] = self.motion_previews.get(self.approved_revision)
                    options['measured_target_jerk'] = self.jerk_samples.get(self.approved_revision)
                if self.visual.get('depth_trend'):
                    self.controller.depth_trend = self.approved_revision in self.trend_revisions
                    self.controller.square_motion = self.visual.get('square_motion', False)
                # Static evidence is valid only for this revision and its original visual deadline.
                if stable and moving and self.approval_exposure == self.stamp:
                    options['static_valid_until'] = self.deadlines[self.approved_revision]
            now = time.monotonic()
            # Only live motion can borrow the observation's remaining lifetime.
            # Frozen/nearby/retreat holds retain their existing admission gates.
            until = now
            if moving and isinstance(getattr(self, 'priority', None), VisualQP):
                until = self.deadlines.get(self.approved_revision, 0.)
            target = TrackingTarget(self.approved_target, sample, 'camera', self.approved_revision,
                                    until, moving, velocity, acceleration, angular,
                                    options.pop('measured_target_jerk', None))
            frames = getattr(self, 'frame_predictor', None)
            if frames is not None and moving:
                forecast = frames.forecast(target, self.approval_exposure, now, self.scale, self.candidate_boundary)
                if forecast is not None:
                    target = forecast
                    velocity = target.velocity
                    self.frame_lead_s = now-sample
            twist = target_feedback(
                self.controller, target, actual, now, self.scale, actual_time=self.feedback.stamp,
                received_time=self.approved_target_time, feedback_age_s=feedback_age,
                measured_target_speed_limit=self.visual['feedforward_max_mps'],
                prediction_trim_s=self.trim_samples.get(self.approved_revision, 0.),
                limit_pursuit=self.visual.get('limit_pursuit', False), **options)
            self.linear_feedforward[:] = self.controller.tracking_feedforward[:3]
            if moving:
                if np.any(self.linear_feedforward):
                    self.feedforward_state = 'active'
                elif velocity is None:
                    self.feedforward_state = 'no_estimate'
                elif not np.any(velocity):
                    self.feedforward_state = 'motion_gate'
                elif self.controller.prediction_expired:
                    self.feedforward_state = 'expired'
                else:
                    self.feedforward_state = 'zero_prediction'
        else:
            twist = super().control_twist(actual, linear_feedforward=self.linear_feedforward, angular_feedforward=angular)
        if getattr(self, 'trial_log', None) is not None:
            self.trial_command = (self.controller.desired_twist.tolist(), twist.tolist(), actual.tolist())
        return self.shape_view(actual, twist)

    def current_view(self):
        if (self.view_source_ok and self.view is not None and self.raw_goal is not None
                and (self.visual['tracking_mode'] == 'center_only' or self.raw_goal.correcting)
                and self.raw_goal.corners is not None and self.fresh()):
            return self.view
        return None

    def shape_view(self, actual, twist):
        view = self.current_view()
        self.view_margin, self.view_limited = None, False
        if view is not None:
            if getattr(self, 'corner_motion', None) is not None:
                view.forecast = self.corner_motion.forecast(self.clock_s(), view.horizon)
            if (isinstance(getattr(self, 'priority', None), VisualQP) and not self.start_pending
                    and not self.boundary and self.guard_state == 'running' and self.frozen_revision is None
                    and self.goal.normal is not None):
                margin = view.margin(view.project(self.raw_goal.corners, matrix(actual) @ view.ec)[0])
                self.view_margin = margin if np.isfinite(margin) else None
                return twist
            shaped, margin, self.view_limited = view.shape(
                self.raw_goal.corners, actual, twist, self.config['control']['linear_speed']*self.scale)
            self.view_margin = margin if np.isfinite(margin) else None
            if not np.array_equal(shaped[:3], twist[:3]):
                previous = self.last_command[:3]
                increment = self.visual['linear_acceleration_mps2']*self.scale/self.config['rate']
                shaped[:3] = capped(previous+capped(shaped[:3]-previous, increment),
                                   self.config['control']['linear_speed']*self.scale)
            return shaped
        return twist

    def connector_clearance(self, q):
        probe = getattr(self, 'connector', None)
        return probe.sample(q) if probe is not None else None

    def connector_scale(self, clearance, velocity):
        if clearance is None:
            return 1.
        self.connector_gap_mm = float(1000.*clearance.distance)
        self.clearance_scale = float(clearance.approach_scale(velocity, self.priority.previous, self.config))
        return self.clearance_scale

    def joint_velocity(self, q, twist, *, moving_reference=False):
        view = self.current_view()
        reference = self.braking_reference()
        normal_axis = None
        align_normal = (self.visual.get('workpoint_feedforward') or
                        (getattr(self, 'velocity_servo', False) and self.visual['tracking_mode'] == 'normal_align'))
        if align_normal and self.frozen_revision is None and self.fresh() and self.goal.normal is not None:
            normal_axis = matrix(self.model.pose(q))[:3, 2]
        self.normal_task_active = moving_reference and normal_axis is not None
        relief = getattr(self, 'roll_relief', None)
        if relief is not None and not (
                moving_reference and normal_axis is not None and view is not None and self.active
                and not self.start_pending and not self.boundary and not self.view_limited
                and self.guard_state == 'running' and self.approved_revision != self.nearby_revision
                and self.approval_fresh() and self.goal.correcting):
            relief.idle('ineligible')
            relief = None
        clearance = self.connector_clearance(q)
        period = None if self.last_jog_tick is None else self.tick_started-self.last_jog_tick
        unified = moving_reference and normal_axis is not None and isinstance(getattr(self, 'priority', None), VisualQP)
        workspace = None
        if unified and self.visual['workspace_min_m'] is not None:
            queued = self.model.pose(q if reference is None else reference)[:3]
            workspace = (np.asarray(self.visual['workspace_min_m']), np.asarray(self.visual['workspace_max_m']), queued)
        velocity, self.joint_constraint_scale = tracking_step(
            q, twist, self.model, self.config, self.scale,
            self.preview_q if self.approved_target is not None else None,
            movej_approach=self.visual.get('movej_candidate', False),
            reference=reference, position_first=view is not None and bool(np.any(twist[3:])),
            envelope=self.joint_stopping_envelope(q), normal_axis=normal_axis, relief=relief, clearance=clearance, period=period,
            priority=getattr(self, 'priority', None) if moving_reference else None,
            view_distance=self.visual.get('distance_m') if view is not None else None,
            view_constraint=(view, self.raw_goal.corners) if unified and view is not None else None,
            workspace=workspace,
            moving_goal=(self.approved_target, self.controller.tracking_goal, self.controller.tracking_feedforward)
                if moving_reference and getattr(self, 'velocity_servo', False) else None)
        if unified:
            self.view_limited = self.view_limited or self.priority.metrics.get('view_limited', False)
        elif view is not None and np.any(velocity):
            scale = view.joint_scale(self.raw_goal.corners, self.model.pose(q), self.model.jacobian(q) @ velocity)
            if scale < 1. and relief is not None and relief.reason in ('active', 'avoiding'):
                # Do not sacrifice camera visibility for extra joint clearance.
                relief.idle('view')
                velocity, self.joint_constraint_scale = tracking_step(
                    q, twist, self.model, self.config, self.scale,
                    self.preview_q if self.approved_target is not None else None,
                    movej_approach=self.visual.get('movej_candidate', False),
                    reference=reference, position_first=bool(np.any(twist[3:])),
                    envelope=self.joint_stopping_envelope(q), normal_axis=normal_axis,
                    priority=getattr(self, 'priority', None), period=period,
                    view_distance=self.visual.get('distance_m'),
                    moving_goal=(self.approved_target, self.controller.tracking_goal,
                                 self.controller.tracking_feedforward))
                scale = view.joint_scale(self.raw_goal.corners, self.model.pose(q), self.model.jacobian(q) @ velocity)
            self.view_limited = self.view_limited or scale < 1.
            velocity *= scale
        velocity *= self.connector_scale(clearance, velocity)
        self.workspace_constraint_scale = self.workspace_speed_scale(q, velocity)
        return velocity*self.workspace_constraint_scale

    def try_retreat(self, q, actual):
        if (self.reopening or self.motion_future or self.first_step or
                not (self.confirmed() or self.preparing_closed()) or
                self.retreat < self.visual['retreat_frames'] or
                (not self.allows_pending_retreat_target() and self.approved_revision != self.revision) or
                not self.approval_fresh()):
            return
        velocity = self.start_step(q, actual)
        if not self.retreat_step_ok(q, actual, velocity):
            self.retreat = 0
            return
        if not self.preparing:
            self.preparing = True
            self.request_motion(True)
        elif self.guard_state == 'prepared':
            self.check_first_step(q, velocity)

    def check_first_step(self, q, velocity):
        if (self.reopening or self.motion_future or self.first_step or self.guard_state != 'prepared'
                or not self.preparing_closed() or not self.validity.service_is_ready()):
            return
        velocity = velocity*self.bound_speed_scale(q, velocity)
        req = GetStateValidity.Request(group_name='arm')
        req.robot_state.joint_state.name = JOINTS
        reference = (self.model.planning_joints(q, self.config.get('zero_feedback_tolerance', 0.))
                     if self.mode == 'real' else q)
        req.robot_state.joint_state.position = (reference+velocity/self.config['rate']).tolist()
        self.first_step = self.validity.call_async(req)
        self.step_requested = time.monotonic()
        rev, generation, epoch = self.approved_revision, self.generation, self.guard_info['epoch']
        checked_joints = q.copy()
        self.first_step.add_done_callback(lambda f: self.first_step_checked(f, rev, generation, epoch, checked_joints))

    def first_step_checked(self, future, rev, generation, epoch, checked_joints):
        if future is not self.first_step:
            return
        self.first_step = None
        if not (self.active and self.guard_state == 'prepared' and self.preparing_closed() and
                generation == self.generation and epoch == self.guard_info.get('epoch') and
                (self.retreat >= self.visual['retreat_frames'] if self.boundary else self.start_pending) and
                rev == self.approved_revision and (rev == self.revision or not self.boundary or
                                                    self.allows_pending_retreat_target()) and
                self.fresh() and self.approval_fresh()):
            return
        try:
            if not future.result().valid:
                self.stop_tracking('视觉首段碰撞检查未通过')
                return
            q, actual = self.actual()
            if np.max(np.abs(q-checked_joints)) > .002:
                return
            velocity = self.start_step(q, actual)
            if self.boundary:
                if not self.retreat_step_ok(q, actual, velocity):
                    self.retreat = 0
                    return
            elif reason := self.blocked(q, velocity):
                self.enter_boundary(reason, joint_step=(q, velocity))
                return
        except (RuntimeError, ValueError) as exc:
            self.stop_tracking(str(exc))
            return
        now = time.monotonic()
        deadline = min(self.deadlines[rev], self.observation_deadline(self.stamp, self.received),
                       now+self.config['command_timeout'])
        if deadline > now:
            self.reopening = True
            self.request_motion(True, prepared_epoch=epoch, valid_until=deadline, checked_joints=checked_joints)

    def retreat_step_ok(self, q, actual, velocity):
        for axis, inward in self.retreat_axes:
            if axis == 3 and self.j4_brake_reserve:
                clearance = q[3]-self.model.lower[3] if inward > 0 else self.model.upper[3]-q[3]
                if clearance <= self.j4_brake_reserve:
                    return False
        if not self.inward(q, velocity):
            return False
        if (self.boundary in VISION_HOLDS and self.approved_revision == self.nearby_revision
                and not np.any(abs(velocity) > 1e-7)):
            return False
        if self.boundary in (STALLED_HOLD, IK_HOLD) and not np.any(abs(velocity) > 1e-7):
            dp, dr = pose_error(self.approved_target, actual)
            return (np.linalg.norm(dp) <= self.config['hold_position_tolerance'] and
                    np.linalg.norm(dr) <= self.config['hold_orientation_tolerance'])
        if self.approved_revision == self.revision or self.boundary in VISION_HOLDS:
            return True
        # A newer, still unapproved exposure can veto a retreat immediately.
        # It never supplies the command sent to Servo.
        return self.inward(q, self.start_step(q, actual, self.goal.pose), self.goal.pose)

    def inward(self, q, velocity, target=None):
        if self.blocked(q, velocity):
            return False
        if self.boundary == NATIVE_BOUND:
            pose, approach = self.bound_approach
            if not np.any(approach):
                # No approach direction was observable. A new checked step may
                # only move joints toward the interior of their own ranges.
                center = (self.model.lower + self.model.upper)*.5
                return bool(np.any(velocity) and
                            np.all(abs(q + velocity/self.config['rate'] - center) <= abs(q-center) + 1e-12))
            weight = self.config['dls_rotation_weight']**2
            direction = approach * np.array([1., 1., 1., weight, weight, weight])
            direction /= np.linalg.norm(direction)
            retreat = np.concatenate(pose_error(self.approved_target if target is None else target, pose))
            return bool(direction @ retreat < -1e-10 and
                        direction @ (self.model.jacobian(q) @ velocity) < -1e-10)
        return all(velocity[i]*direction > 1e-7 for i, direction in self.retreat_axes)

    def bound_speed_scale(self, q, velocity):
        envelope = self.joint_stopping_envelope(q)
        position = np.where(velocity > 0, envelope.upper, envelope.lower)
        _, scale = limit_joint_velocity(position, velocity, self.model.lower, self.model.upper,
            self.config['joint_acceleration'], self.config['joint_margin'], self.config['command_timeout'])
        return scale

    def workspace_speed_scale(self, q, velocity):
        if self.visual['workspace_min_m'] is None or not np.any(velocity):
            return 1.
        p = self.model.pose(q)[:3]
        linear = self.model.jacobian(q)[:3] @ velocity
        ref = self.braking_reference()
        ref_p = p if ref is None else self.model.pose(ref)[:3]
        acceleration = self.visual['linear_acceleration_mps2']*self.scale
        latency = self.config['command_timeout']
        scale = 1.
        for x, queued, speed, low, high in zip(p, ref_p, linear,
                self.visual['workspace_min_m'], self.visual['workspace_max_m']):
            if abs(speed) > 1e-10:
                room = high-max(x, queued) if speed > 0. else min(x, queued)-low
                scale = min(scale, braking_speed(room, acceleration, latency)/abs(speed))
        return scale

    def braking_reference(self):
        # Both nodes run in the same local launch. Use Guard's validated knot
        # only to reduce outward motion, never as a replacement for actual FK.
        queued = self.fresh_queued_motion()
        ref = self.guard_info.get('servo_reference_rad')
        received = self.guard_info.get('reference_received', 0.)
        if (self.guard_state == 'running' and ref is not None and (queued is None or received > queued[3]) and
                0. <= time.monotonic()-received <= self.config['command_timeout']):
            ref = np.asarray(ref, dtype=float)
            if ref.shape == (6,) and np.isfinite(ref).all():
                return ref
        return queued[0] if queued is not None else None

    def fresh_queued_motion(self):
        queued = self.queued_joint_motion
        timeout = self.config['command_timeout']
        if (self.guard_state == 'running' and queued is not None and
                0. <= time.monotonic()-queued[3] <= timeout and
                -timeout <= self.clock_s()-queued[2] <= timeout):
            return queued
        return None

    def fresh_measured_motion(self):
        measured = self.measured_joint_motion
        if (measured is not None and
                0. <= time.monotonic()-measured[2] <= self.config['command_timeout'] and
                -.1 <= self.clock_s()-measured[1] <= self.config['command_timeout']):
            return measured
        return None

    def joint_stopping_envelope(self, q):
        motion = []
        timeout = self.config['command_timeout']
        if (measured := self.fresh_measured_motion()) is not None:
            velocity, stamp, _ = measured
            motion.append((q, velocity, timeout+max(0., self.clock_s()-stamp)))
        if (queued := self.fresh_queued_motion()) is not None:
            position, velocity, _, received = queued
            # Servo can have one unpublished knot ahead of Guard's last
            # accepted one. Reserve it and the next command tick.
            motion.append((position, velocity, 2./self.config['rate']+time.monotonic()-received))
        return stopping_envelope(q, self.model, self.config, reference=self.braking_reference(),
                                 motion=motion, j4_reserve=self.j4_brake_reserve)

    def brake_near_joint_limit(self, q):
        envelope = self.joint_stopping_envelope(q)
        if envelope.hold:
            self.enter_boundary(envelope.hold, joint_step=(q, self.last_joint_speed))
            return True
        if not envelope.braking:
            return False
        self.joint_brake_reason = envelope.braking
        self.controller.pause_updates()
        self.brake_sample = None
        self.linear_until = 0.
        self.recovery_weight = self.bound_scale = 0.
        self.linear_feedforward[:] = 0.
        self.last_command = np.zeros(6)
        self.publish_twist(self.last_command)
        return True

    def braking_position(self, q, velocity):
        ref = self.braking_reference()
        if ref is None:
            return q
        return np.where(velocity > 0, np.maximum(q, ref), np.minimum(q, ref))

    def blocked(self, q, velocity):
        if not np.any(velocity):
            return ''
        horizon = self.config['command_timeout']
        position = self.braking_position(q, velocity)
        # The shared braking model bounds outward travel over the command
        # horizon. At the face, inspect the original sign before clipping to zero.
        joints = joint_boundary(position, self.model.lower, self.model.upper, self.config['joint_margin'],
                                velocity)
        if joints or self.visual['workspace_min_m'] is None:
            return joints
        p = self.model.pose(q)[:3]
        dp = self.model.jacobian(q)[:3] @ velocity
        for axis, x, v, low, high in zip('XYZ', p, dp, self.visual['workspace_min_m'],
                                         self.visual['workspace_max_m']):
            if x + v*horizon <= low and v < -1e-10:
                return f'工作空间 {axis}下限'
            if x + v*horizon >= high and v > 1e-10:
                return f'工作空间 {axis}上限'
        return ''

    def approach_limit_reason(self, q, actual):
        target = self.goal.pose
        if self.visual['workspace_min_m'] is not None:
            position_tol = self.config['hold_position_tolerance']
            for axis, x, goal, low, high in zip('XYZ', actual[:3], target[:3],
                    self.visual['workspace_min_m'], self.visual['workspace_max_m']):
                if goal < low and x <= low+position_tol:
                    return f'工作空间 {axis}下限'
                if goal > high and x >= high-position_tol:
                    return f'工作空间 {axis}上限'
        desired = np.concatenate(pose_error(target, actual))
        direction = damped_joint_velocity(q, desired, self.model, self.config, self.scale)
        faces = joint_boundary(q, self.model.lower, self.model.upper, self.config['joint_margin']*2., direction)
        return faces or IK_HOLD

    def wrist_goal_changed(self, target):
        return (np.linalg.norm(target[:3]-self.wrist_hold_pose[:3]) > self.visual['stationary_position_m']
                or np.linalg.norm(normal_error(target, self.wrist_hold_pose)) >
                np.deg2rad(self.visual['stationary_angle_deg']))

    def wrist_stalled(self, q, actual):
        # Compare the full visual goal across partial IK retries. An occasional
        # full IK approval does not imply the measured tool has made progress.
        progress = getattr(self, 'wrist_progress', None)
        if progress is None:
            return False
        if (self.goal.normal is None or self.frozen_revision is not None or
                not self.fresh() or not self.approval_fresh()):
            progress.reset()
            return False
        close = []
        for i in (3, 4, 5):
            if q[i]-self.model.lower[i] < np.deg2rad(12.):
                close.append(f'J{i+1} 近下限')
            elif self.model.upper[i]-q[i] < np.deg2rad(12.):
                close.append(f'J{i+1} 近上限')
        if not close:
            progress.reset()
            return False
        target = self.goal.pose
        errors = (np.linalg.norm(target[:3]-actual[:3]), np.linalg.norm(normal_error(target, actual)))
        stamp = self.feedback.stamp
        if progress.samples and stamp-progress.samples[-1][0] > self.visual['max_age_s']:
            progress.reset()
        if progress.samples and (
                np.linalg.norm(target[:3]-self.wrist_reference[:3]) > 2*self.visual['stationary_position_m'] or
                np.linalg.norm(normal_error(target, self.wrist_reference)) > 2*np.deg2rad(self.visual['stationary_angle_deg'])):
            progress.reset()
        if not progress.samples:
            self.wrist_reference = target.copy()
        limited = errors[0] <= .008 and errors[1] > np.deg2rad(5.)
        if not progress.update(stamp, errors, (self.config['hold_position_tolerance'],
                                              self.config['hold_orientation_tolerance']),
                               limited=limited, position_first=True):
            return False
        self.wrist_detail = '、'.join(close) + f'，法向偏差 {np.rad2deg(errors[1]):.1f}°'
        return True

    def approach_stalled(self, actual):
        goal = self.goal.pose
        tolerances = (self.config['hold_position_tolerance'], self.config['hold_orientation_tolerance'])
        if self.approach_goal is not None:
            change = pose_error(goal, self.approach_goal)
            if any(np.linalg.norm(error) > 2.*tol for error, tol in zip(change, tolerances)):
                self.approach_goal = None
        if self.approach_goal is None:
            self.approach_goal = goal.copy()
            self.approach_progress.reset()
        errors = tuple(np.linalg.norm(error) for error in pose_error(self.approach_goal, actual))
        return self.approach_progress.update(self.feedback.stamp, errors, tolerances, limited=True,
                                             position_first=True)

    def brake_weight(self):
        if (self.brake_sample is None or not self.active or self.guard_state != 'running' or
                self.boundary or self.start_pending or self.reopening or not self.source_ok or
                self.ik_wait_reason or
                (self.input_reason and not self.input_reason.startswith('观测已过期'))):
            return 0.
        _, deadline, _ = self.brake_sample
        if self.frozen_revision is not None:
            if (not self.miss_source_ok or self.approved_revision != self.frozen_revision
                    or self.clock_s() < self.miss_stamp):
                return 0.
            observation = self.observation_deadline(self.miss_stamp, self.miss_received)
        else:
            observation = self.observation_deadline(self.stamp, self.received)
        overdue = max(0., time.monotonic()-min(deadline, observation))
        return max(0., 1.-overdue/self.visual['brake_window_s'])

    def publish_twist(self, values, *, joint_step=None):
        jog = super().publish_twist(values, joint_step=joint_step)
        self.last_jog_tick = self.tick_started if jog is not None and np.any(values) else None
        self.last_joint_speed = np.asarray(jog.velocities) if jog is not None else np.zeros(6)
        if (isinstance(getattr(self, 'priority', None), VisualQP) and joint_step is not None
                and self.priority.metrics.get('solver') == 'joint_qp'):
            achieved = self.model.jacobian(joint_step[0]) @ self.last_joint_speed
            self.controller.accept_velocity(achieved)
            self.priority.metrics['achieved'] = achieved.tolist()
        if getattr(self, 'trial_log', None) is not None and jog is not None:
            desired, limited, tcp = self.trial_command or (None, None, None)
            self.trial_command = None
            if tcp is None and self.active:
                sample = getattr(self, 'tick_feedback_pose', None)
                if sample is not None and sample[0] == self.feedback.stamp:
                    tcp = sample[1]
            if tcp is None and self.active and self.record_trial_observations and self.feedback.q is not None:
                tcp = self.model.pose(self.feedback.q).tolist()
            self.trial_log.write(json.dumps(dict(
                command_stamp=stamp_seconds(jog), feedback_stamp=self.feedback.stamp,
                tick_monotonic_s=self.tick_started, feedback_received_monotonic_s=getattr(self.feedback, 'received', None),
                feedback_tcp_pose=tcp, approved_target=None if self.approved_target is None else self.approved_target.tolist(),
                joints_rad=None if self.feedback.q is None else self.feedback.q.tolist(),
                jog_rad_s=self.last_joint_speed.tolist(), speed_scale=self.scale, guard=self.guard_state,
                active=self.active, generation=self.generation, approved_revision=self.approved_revision,
                nearby_approach=getattr(self, 'nearby_motion', ''),
                frame_prediction=self.frame_predictor.status if getattr(self, 'frame_predictor', None) else None,
                frame_lead_s=getattr(self, 'frame_lead_s', None),
                approved_exposure_s=self.approval_exposure,
                guard_visual_mode=self.guard_info.get('visual_mode'), guard_epoch=self.guard_info.get('epoch'),
                waiting=self.waiting_frame, boundary=self.boundary, joint_brake_reason=self.joint_brake_reason,
                pose_retry=getattr(self, 'pose_retry_until', None) is not None,
                movej_decelerating=getattr(self, 'pending_visual_hold', None) is not None,
                joint_bound_scale=self.bound_scale, joint_constraint_scale=self.joint_constraint_scale,
                workspace_scale=self.workspace_constraint_scale, view_limited=self.view_limited,
                target_id=self.aruco_selection.locked if self.target_type == 'aruco' else getattr(self, 'trial_identity', 'chessboard'),
                position_normal=self.normal_task_active, servo_code=getattr(self, 'servo_code', None),
                stop_servo_code=self.guard_info.get('stop_servo_code'),
                connector_gap_mm=self.connector_gap_mm,
                clearance_scale=self.clearance_scale,
                task_priority=self.priority.metrics if getattr(self, 'priority', None) is not None and desired is not None else None,
                motion_diagnostics=getattr(self.controller, 'motion_diagnostics', None) if desired is not None else None,
                prediction_trim_s=self.trim_samples.get(self.approved_revision),
                estimated_oscillation_hz=getattr(getattr(self, 'workpoint_motion', None), 'oscillation_hz', None),
                feedforward_state=getattr(self, 'feedforward_state', None),
                roll_relief_state=getattr(getattr(self, 'roll_relief', None), 'reason', None),
                estimated_velocity_mps=(self.feedforward_samples[self.approved_revision].tolist()
                    if self.approved_revision in self.feedforward_samples else None),
                estimated_acceleration_mps2=(self.acceleration_samples[self.approved_revision].tolist()
                    if self.approved_revision in self.acceleration_samples else None),
                linear_feedforward_mps=self.linear_feedforward.tolist(),
                pbvs=getattr(self.controller, 'linear_trial', None) if desired is not None else None,
                frozen=self.frozen_revision is not None, desired_twist=desired, limited_twist=limited))+'\n')

    def advance_recovery(self):
        self.recovery_weight = min(1., self.recovery_weight +
                                   1./(self.config['rate']*self.visual['brake_window_s']))

    def send_tracking_step(self, q, velocity, command, deadline):
        # Smooth the return from a camera gap at the existing servo tick rate.
        VisualBackend.advance_recovery(self)
        self.bound_scale = self.bound_speed_scale(q, velocity*self.recovery_weight)
        weight = self.recovery_weight*self.bound_scale
        velocity = velocity*weight
        self.last_command = command*(weight*self.workspace_constraint_scale)
        self.publish_twist(self.last_command, joint_step=(q, velocity))
        stamp = getattr(self, 'approval_exposure', None)
        if (stamp is not None and self.frozen_revision is None and np.any(velocity)
                and self.approved_revision != getattr(self, 'command_revision', None)
                and getattr(self, 'approval_time', None) is not None):
            self.command_revision = self.approved_revision
            now = time.monotonic()
            self.log.write(json.dumps(dict(event='tracked_command', source_stamp=stamp, revision=self.approved_revision,
                exposure_to_command_s=self.clock_s()-stamp,
                receive_to_approval_s=self.approval_time-self.approved_target_time,
                approval_to_command_s=now-self.approval_time))+'\n')
        if self.frozen_revision is not None:
            deadline = self.observation_deadline(self.miss_stamp, self.miss_received)
        else:
            deadline = min(deadline, self.observation_deadline(self.stamp, self.received))
        if np.any(velocity) and deadline > time.monotonic():
            self.brake_sample = (velocity.copy(), deadline, self.scale)
        else:
            self.brake_sample = None
        return velocity

    def brake_on_gap(self, q, actual, weight):
        # Only slow an already issued command. Limit travel to its original
        # reference and check the current measured joints on each braking tick.
        velocity, _, scale = self.brake_sample
        self.linear_feedforward[:] = 0.
        weight = min(weight, self.scale/max(scale, 1e-12), self.recovery_weight)
        twist = self.model.jacobian(q) @ velocity
        limits = self.config['control']
        for speed, limit in ((twist[:3], limits['linear_speed']), (twist[3:], limits['angular_speed'])):
            weight = min(weight, self.scale*limit/max(np.linalg.norm(speed), 1e-12))
        dt = 1./self.config['rate']
        if self.approved_target is not None:
            references = [self.approved_target]
            if self.fresh():
                references.append(self.goal.pose)
            for target in references:
                for error, speed in zip(pose_error(target, actual), (twist[:3], twist[3:])):
                    norm2 = float(speed @ speed)
                    if norm2 > 1e-12:
                        weight = min(weight, float(error @ speed)/(dt*norm2))
        else:
            weight = 0.
        self.recovery_weight = max(0., weight)
        velocity = velocity*self.recovery_weight
        weight = self.connector_scale(self.connector_clearance(q), velocity)
        velocity *= weight
        workspace_scale = self.workspace_speed_scale(q, velocity)
        velocity *= workspace_scale
        reason = self.blocked(q, velocity)
        if reason:
            self.enter_boundary(reason, joint_step=(q, velocity))
            self.last_command = np.zeros(6)
            return
        scale = self.bound_speed_scale(q, velocity)
        velocity = velocity*scale
        self.last_command = twist*(self.recovery_weight*weight*scale*workspace_scale)
        if np.any(velocity):
            self.publish_twist(self.last_command, joint_step=(q, velocity))
        elif self.fresh() or self.frozen_revision is not None:
            # A reversal may require zero while the new IK is in flight.
            # Leave that validation alive so the next tick can use its result.
            self.brake_sample = None
            self.publish_twist(self.last_command)
        else:
            self.revoke_visual_command()

    def tick(self):
        self.tick_started = time.monotonic()
        self.frame_lead_s = None
        if getattr(self, 'frame_predictor', None) is not None:
            self.frame_predictor.status = 'inactive'
        self.normal_task_active = False
        self.connector_gap_mm, self.clearance_scale = None, 1.
        self.feedforward_state = 'no_tracking_command'
        if getattr(self, 'roll_relief', None) is not None:
            self.roll_relief.reason = 'idle'
        self.tick_feedback_pose = None
        self.trial_command = None
        self.joint_brake_reason = ''
        self.heartbeat.publish(Float64(data=time.time()))
        if not self.ensure_switched():
            return
        command = np.zeros(6)
        if self.active:
            try:
                if getattr(self, 'expected_lens', None) is not None and (self.view is None or not self.view_source_ok):
                    raise ValueError('D405 投影参数或来源无效')
                if time.monotonic()-self.panel_seen > .6:
                    raise ValueError('RViz 面板连接中断')
                if self.motion_future and time.monotonic()-self.motion_requested > 1.:
                    raise ValueError('Guard 服务超时')
                if self.first_step and time.monotonic()-self.step_requested > 1.:
                    raise ValueError('视觉首段碰撞检查超时')
                q, actual = self.actual()
                if getattr(self, 'trial_log', None) is not None:
                    self.tick_feedback_pose = self.feedback.stamp, actual.tolist()
                ready = self.observation_ready()
                if self.pending_visual_hold is not None or self.pose_retry_until is not None:
                    self.check_movej_braking(q)
                if (self.guard_state == 'running' and not self.boundary and self.goal is not None and
                        self.brake_near_joint_limit(q)):
                    return
                awaiting_ik = (ready and self.brake_sample is not None and
                               self.approved_target is not None and not self.approval_fresh() and
                               time.monotonic() >= self.linear_until)
                if (not ready or awaiting_ik) and (weight := self.brake_weight()) > 0.:
                    if awaiting_ik:
                        self.controller.pause_updates()
                    self.brake_on_gap(q, actual, weight)
                    return
                if (ready and not self.boundary and not self.approval_fresh() and
                        self.unverified_since is not None and
                        time.monotonic()-self.unverified_since > self.visual['tracking_loss_timeout_s']):
                    self.enter_boundary(LOST_HOLD if self.frozen_revision is not None else
                                        self.approach_limit_reason(q, actual),
                                        joint_step=(q, np.zeros(6)))
                    return
                if not ready:
                    self.recovery_weight = 0.
                    self.last_command = command.copy()
                    self.publish_twist(command)
                    return
                if self.boundary:
                    if (self.reopening and self.guard_state == 'running' and
                            self.guard_info.get('stop_generation') == self.generation and
                            self.approval_fresh() and (self.allows_pending_retreat_target() or
                                                       self.approved_revision == self.revision)):
                        candidate = self.control_twist(actual)
                        velocity = self.joint_velocity(q, candidate, moving_reference=True)
                        if self.retreat_step_ok(q, actual, velocity):
                            if self.boundary in (LOST_HOLD, ARRIVED_HOLD, NEARBY_HOLD, STALLED_HOLD):
                                self.event('target_reacquired', '棋盘重新可见，新目标已验证，恢复跟踪')
                            elif self.boundary == DELAY_HOLD:
                                self.event('delayed_input_recovered', '新鲜棋盘位姿已验证，Guard 已恢复')
                            elif self.boundary == IK_HOLD:
                                self.event('ik_recovered', '已验证可达目标，Guard 已恢复')
                            else:
                                self.event('boundary_recovered', '已退回，Guard 已恢复')
                            self.boundary, self.preparing, self.reopening, self.retreat = '', False, False, 0
                            self.reason = '视觉跟踪中'
                            command = candidate
                        elif np.any(velocity) or not self.retreat_step_ok(q, actual, self.start_step(q, actual)):
                            self.enter_boundary(self.boundary)
                    else:
                        self.try_retreat(q, actual)
                elif self.start_pending and self.approval_fresh():
                    if (self.reopening and self.guard_state == 'running' and
                            self.guard_info.get('stop_generation') == self.generation):
                        self.start_pending = self.preparing = self.reopening = False
                        self.reason = '视觉跟踪中'
                    elif self.guard_state == 'prepared' and self.preparing_closed():
                        velocity = self.start_step(q, actual)
                        if reason := self.blocked(q, velocity):
                            self.enter_boundary(reason, joint_step=(q, velocity))
                        else:
                            self.check_first_step(q, velocity)
                    else:
                        self.begin_tracking()
                elif self.guard_state == 'running' and (
                        self.approval_fresh() or time.monotonic() < self.linear_until):
                    self.unverified_since = None
                    if self.approval_fresh():
                        self.linear_until = 0.
                        command = self.control_twist(actual)
                        if self.frozen_revision is not None and self.frozen_settled(q, actual):
                            partial = self.approved_revision == self.nearby_revision
                            self.request_visual_hold(NEARBY_HOLD if partial else ARRIVED_HOLD)
                            return
                    else:
                        limit = self.config['linear_speed']*self.scale
                        command[:3] = self.previous_linear*min(1., limit/max(np.linalg.norm(self.previous_linear), 1e-12))
                    velocity = self.joint_velocity(q, command, moving_reference=self.approval_fresh())
                    reason = self.blocked(q, velocity)
                    if reason:
                        self.enter_boundary(reason, joint_step=(q, velocity))
                        command[:] = 0.
                    elif self.frozen_revision is not None and self.frozen_stalled(q, actual, velocity):
                        self.request_visual_hold(STALLED_HOLD, joint_step=(q, velocity))
                        return
                    elif self.wrist_stalled(q, actual):
                        self.request_visual_hold(WRIST_HOLD, joint_step=(q, velocity))
                        return
                    elif self.fresh() and self.approval_fresh() and self.nearby_motion and (
                            self.approved_revision == self.nearby_revision) and self.approach_stalled(actual):
                        reason = self.approach_limit_reason(q, actual)
                        if reason == IK_HOLD:
                            self.request_visual_hold(reason, joint_step=(q, velocity))
                        else:
                            self.enter_boundary(reason, joint_step=(q, velocity))
                        return
                elif self.guard_state == 'running' or self.start_pending:
                    if self.unverified_since is None:
                        self.unverified_since = time.monotonic()
            except ValueError as exc:
                command[:] = 0.
                self.stop_tracking(str(exc))
        if np.any(command) and (not (self.fresh() or self.frozen_ready()) or
                (not self.approval_fresh() and time.monotonic() >= self.linear_until)):
            command[:] = 0.
        self.last_command = command.copy()
        if np.any(command):
            self.send_tracking_step(q, velocity, command, self.deadlines.get(self.approved_revision, self.linear_until))
        else:
            self.linear_feedforward[:] = 0.
            self.brake_sample = None
            self.bound_scale = 1.
            self.joint_constraint_scale = 1.
            self.workspace_constraint_scale = 1.
            self.publish_twist(command)

    def frozen_settled(self, q, actual):
        dp, dr = pose_error(self.approved_target, actual)
        if (np.linalg.norm(dp) > self.config['hold_position_tolerance'] or
                np.linalg.norm(dr) > self.config['hold_orientation_tolerance'] or
                not self.controller.motion_settled):
            self.settle_q = None
        elif self.settle_q is None or np.max(abs(q-self.settle_q)) > self.config['hold_joint_stability']:
            self.settle_q, self.settle_since = q.copy(), time.monotonic()
        elif time.monotonic()-self.settle_since >= self.config['hold_settle_time']:
            return True
        return False

    def frozen_stalled(self, q, actual, velocity):
        dp, dr = pose_error(self.approved_target, actual)
        return self.frozen_progress.update(
            self.feedback.stamp, (np.linalg.norm(dp), np.linalg.norm(dr)),
            (self.config['hold_position_tolerance'], self.config['hold_orientation_tolerance']),
            limited=min(self.joint_constraint_scale, self.workspace_constraint_scale,
                        self.bound_speed_scale(q, velocity)) < .999)

    def visual_status(self):
        g = self.goal
        branch = '中心跟踪 · 锁定工具姿态' if self.visual['tracking_mode'] == 'center_only' else LABEL[bool(g and g.correcting)]
        visible = g is not None and self.frozen_revision is None and self.fresh()
        detail = self.reason
        input_detail = self.input_reason
        gap_detail = '短时迟帧，减速' if self.waiting_frame and self.brake_sample is not None else '等待新鲜棋盘帧 · 零速'
        if self.pending_visual_hold is not None:
            gap_detail = '保持前减速'
        elif self.pose_retry_until is not None:
            gap_detail = '位姿无效，减速等待新观测'
        nearby = self.nearby_motion if (
            self.approved_revision == self.nearby_revision and self.approval_fresh()) else ''
        if self.boundary in VISION_HOLDS:
            if self.preparing:
                phase = self.guard_reason
            elif self.retreat:
                phase = '新帧已到，正在验证'
            elif self.confirmed():
                phase = '已停稳，等待可行目标' if visible or self.boundary == IK_HOLD else '已停稳，等待棋盘'
            else:
                phase = '已请求保持，等待停稳'
            if visible:
                limit = self.candidate_boundary(g.pose) if self.raw_goal is not None else ''
                target = f' · 完整目标触及{limit}，验证接近点' if limit else ''
                detail = f'棋盘可见{target} · {phase}'
                if self.boundary == WRIST_HOLD:
                    detail = f'{self.wrist_detail} · {WRIST_HOLD} · {phase}'
            else:
                detail = f'{self.boundary} · {phase}'
        elif self.boundary:
            phase = ('已退回，正在验证' if self.reopening or self.retreat else
                     '机械臂已停稳，等待棋盘退回' if self.confirmed() else '已请求暂停，等待停稳')
            label = '关节受限' if self.boundary.startswith(('J', NATIVE_BOUND)) else '到达边界'
            detail = f'{label} {self.boundary} · {phase}'
        elif self.active and self.goal is None:
            detail = '跟踪已开启，等待棋盘出现'
        elif self.active and self.preparing:
            detail = self.guard_reason
        elif self.active and self.joint_brake_reason:
            detail = f'{self.joint_brake_reason} · 正在减速'
        elif self.active and self.waiting_frame:
            detail = gap_detail
        elif self.frozen_revision is not None:
            detail = '棋盘暂不可见，继续前往最后可见目标' if self.approval_fresh() else '棋盘暂不可见，正在验证最后目标'
        elif self.active and self.ik_wait_reason:
            detail = '正在验证可行接近点' + (' · 沿已验证目标接近' if self.approval_fresh() else ' · 原位等待')
        elif self.active and self.guard_state == 'running' and g is not None:
            detail = ('接近关节边界，跟踪减速 · ' if min(self.bound_scale, self.joint_constraint_scale) < .999
                      else '') + branch
            relief = getattr(getattr(self, 'roll_relief', None), 'reason', None)
            if relief == 'active':
                detail += ' · 零空间避限中'
            elif relief == 'avoiding':
                detail += ' · 零空间避让连接件'
            if self.clearance_scale < .999:
                detail += ' · 连接件接近前臂，减速'
            if self.view_limited and self.fresh():
                detail += ' · 视野约束'
            if self.workspace_constraint_scale < .999:
                detail += ' · 接近工作空间边界，减速'
            if nearby:
                detail += ' · '+nearby
                if getattr(self, 'nearby_reason', ''):
                    detail += f'（{self.nearby_reason}）'
        elif not self.active and self.reason == '等待反馈' and (issue := self.start_issue()):
            detail = issue
        elif not self.active and self.fresh():
            if self.reason.startswith(('棋盘观测', '棋盘来源异常', '关节反馈来源异常')):
                detail = '棋盘识别已恢复 · 等待开启跟踪'
                input_detail = '上次停止：'+self.reason
            else:
                prefix = '' if self.reason == '等待反馈' else self.reason+' · '
                detail = prefix+'预览 · '+branch
        tcp_center = (self.geometry.ec[:3, :3] @ g.camera_center + self.geometry.ec[:3, 3]
                      if visible else None)
        if visible:
            if g.alpha is not None:
                if self.visual.get('pose_source') == 'rgb_pnp' and not self.live_camera:
                    detail = pnp_status(detail, branch, g.alpha)
                detail += f' | 垂直偏差 {g.alpha:.1f}°（目标 0°）'
            detail += f' | TCP 距离 {np.linalg.norm(tcp_center)*100:.1f} cm，横偏 {np.linalg.norm(tcp_center[:2])*1000:.1f} mm'
        if self.live_camera:
            detail = '实景预演（模拟机械臂） · ' + detail
        status = dict(state=self.target_text(detail),
            servo_ready=self.switched and self.ik.service_is_ready() and self.gate.service_is_ready(),
            visual_branch=branch if g is not None else None, tracking_mode=self.visual['tracking_mode'],
            angle_deg=g.alpha if visible else None,
            boundary='' if self.boundary in VISION_HOLDS else self.boundary,
            waiting_for_target=self.active and (g is None or self.boundary in (LOST_HOLD, ARRIVED_HOLD,
                                                                              NEARBY_HOLD, STALLED_HOLD)),
            frozen_target=self.frozen_revision is not None, frozen_revision=self.frozen_revision,
            frozen_progress_hold=self.boundary == STALLED_HOLD,
            target_ik_hold=self.boundary == IK_HOLD,
            nearby_motion=nearby or None,
            workspace_constraint_scale=self.workspace_constraint_scale,
            last_missing_exposure=self.miss_stamp or None,
            delayed_input_hold=self.boundary == DELAY_HOLD,
            retreat_frames=self.retreat, source_stamp=self.stamp, age_s=self.clock_s()-self.stamp if g else None,
            receive_age_s=time.monotonic()-self.received if self.received else None,
            waiting_frame=self.waiting_frame, braking_on_gap=self.waiting_frame and self.brake_sample is not None,
            view_geometry_available=self.view_source_ok and self.view is not None,
            view_margin_px=self.view_margin if visible else None,
            view_limited=self.view_limited and visible,
            tcp_center_m=tcp_center.tolist() if tcp_center is not None else None, source_ok=self.source_ok,
            camera_center_m=g.camera_center.tolist() if g else None, input_detail=self.target_text(input_detail))
        if getattr(self, 'local_rgbd', False):
            status['sim_tracking_display'] = True
        if getattr(self, 'priority', None) is not None:
            status.update(position_normal=self.normal_task_active,
                          roll_error_deg=self.priority.metrics.get('roll_deg') if self.normal_task_active else None,
                          servo_code=self.servo_code, connector_gap_mm=self.connector_gap_mm,
                          clearance_scale=self.clearance_scale, roll_relief_state=getattr(self.roll_relief, 'reason', None))
        if hasattr(self, 'aruco_selection'):
            name, count = self.aruco_options[:2]
            status.update(visual_target_type=self.target_type, visual_target_selectable=bool(self.can_select_target()),
                          visual_aruco_dictionary=name, visual_aruco_count=count,
                          visual_requested_id=self.aruco_selection.requested,
                          visual_locked_id=self.aruco_selection.locked,
                          visual_detected_ids=(self.aruco_ids if self.clock_s()-self.aruco_stamp <= self.visual['max_age_s']
                                               else []))
        return status

    def diagnostics(self):
        status = self.visual_status()
        status.update(controller=self.config['control']['joint_command_mode'] if getattr(self, 'velocity_servo', False) else 'direct_pbvs', active=self.active, guard=self.guard_state, generation=self.generation,
                      joint_bound_speed_scale=self.bound_scale,
                      joint_constraint_scale=self.joint_constraint_scale,
                      joint_brake_reason=self.joint_brake_reason,
                      estimated_acceleration_mps2=(self.acceleration_samples[self.approved_revision].tolist()
                    if self.approved_revision in self.acceleration_samples else None),
                linear_feedforward_mps=self.linear_feedforward.tolist(),
                      approved=self.approved_target.tolist() if self.approved_target is not None else None,
                      guard_stop={k: self.guard_info.get(k) for k in (
                          'stop_generation', 'gate_closed', 'stop_settled', 'stop_confirmed')},
                      approved_exposure_s=self.exposure_stamps.get(self.approved_revision),
                      diagnostic_time_s=self.clock_s(), feedback_stamp_s=self.feedback.stamp,
                      received=self.received, bracket_s=self.gap, command=self.last_command.tolist())
        if self.feedback.q is not None:
            status.update(feedback_tcp_m=self.model.pose(self.feedback.q)[:3].tolist(), measured_joints_rad=self.feedback.q.tolist(),
                          requested_joint_speed_rad_s=self.last_joint_speed.tolist())
        if (measured := self.fresh_measured_motion()) is not None:
            status['measured_joint_speed_rad_s'] = measured[0].tolist()
        if (queued := self.fresh_queued_motion()) is not None:
            status.update(queued_joints_rad=queued[0].tolist(), queued_joint_speed_rad_s=queued[1].tolist(),
                          queued_joint_stamp=queued[2])
        if self.goal is not None:
            status.update(center_m=self.goal.center.tolist(), normal=self.goal.normal.tolist() if self.goal.normal is not None else None,
                          candidate=self.goal.pose.tolist(), measured_tcp=pose7(self.measured).tolist(),
                          normal_sign=self.geometry.sign, viewing_cos=self.goal.viewing_cos)
            status.update(raw_center_m=self.raw_goal.center.tolist(),
                          raw_normal=self.raw_goal.normal.tolist() if self.raw_goal.normal is not None else None,
                          raw_candidate=self.raw_goal.pose.tolist())
            markers = []
            for i, (origin, direction, color) in enumerate((
                (self.measured[:3, 3], self.measured[:3, 2], (0.2, .5, 1.)),
                (self.goal.center, self.goal.normal, (.2, 1., .3)))):
                if direction is None:
                    continue
                m = Marker(ns='board_axes', id=i, type=Marker.ARROW)
                m.header.frame_id = 'base_link'
                m.pose.orientation.w = 1.
                m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                            for p in (origin, origin+.10*direction)]
                m.scale.x, m.scale.y, m.scale.z = .006, .012, .015
                m.color.r, m.color.g, m.color.b = color
                m.color.a = 1.
                m.lifetime.nanosec = 300000000
                markers.append(m)
            if self.fresh():
                self.markers.publish(MarkerArray(markers=markers))
        self.log.write(json.dumps(status, ensure_ascii=False)+'\n')

    def destroy_node(self):
        if self.exposure_reader is not None:
            self.exposure_reader.close()
        if self.endpoint_log is not None:
            self.endpoint_log.close()
        if self.trial_log is not None:
            self.trial_log.close()
        self.log.close()
        super().destroy_node()


if __name__ == '__main__':
    main(VisualBackend)
