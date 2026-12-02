"""Guarded execution of the four-board tour on the existing Servo stack."""
from collections import deque
import csv
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from control_msgs.msg import JointJog
from geometry_msgs.msg import Point
from moveit_msgs.srv import ServoCommandType
import numpy as np
import yaml
from piper_servo_tracking.srv import ExecutePreparedPlan, VisionMotion
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray

from scripts.task.servo_tracking.cartesian_control import CartesianController
from scripts.task.servo_tracking.core import JOINTS, FreshJoints, RobotModel, damped_joint_velocity, load_config, pose_error
from scripts.task.servo_tracking.node import main
from scripts.task.visual_servo.geometry import matrix
from scripts.tools.gamepad_control.motion import limit_joint_velocity
from .configuration import check_observation
from .coordinator import PlanRequest, VisitOrder
from .perception import LocalReference, Observations, alignment, angle_deg, joints_at, tcp_goal, transform_points
from .planning import Planner, Scene, ik_request, read_ik
from .simulation import FixedBoards

TERMINAL = ('idle', 'complete', 'stopped')
PATH_STAGES = {'observe': 'observation_move', 'visit': 'approach', 'return': 'return_move', 'withdraw': 'withdraw'}
STAGES = {
    'idle': '待启动', 'observation_plan': '规划到观察位', 'observation_move': '前往观察位',
    'observing': '观察位采样', 'handoff': '撤离后交接', 'approach': '预接近',
    'local': '局部视觉对准', 'local_stop': '确认停稳', 'withdraw_plan': '准备撤离',
    'withdraw': '撤离', 'return_move': '返回观察位', 'waiting': '等待新板',
    'complete': '本轮结束', 'stopped': '已停止',
}


class VisitNode(Node):
    def __init__(self):
        super().__init__('servo_backend')
        directory = Path(self.declare_parameter('visit_log_dir', '').value)
        self.settings = yaml.safe_load(Path(self.declare_parameter('visit_config', '').value).read_bytes())
        self.mode = self.declare_parameter('mode', 'sim').value
        self.real = self.mode == 'real'
        self.config = load_config(self.declare_parameter('config_file', '').value,
                                  self.declare_parameter('control_config_file', '').value)
        description = self.declare_parameter('robot_description', '').value
        self.model = RobotModel(description)
        joint6_offset = self.declare_parameter('simulation_joint6_offset', 0.).value
        self.observation_q = check_observation(
            self.settings, description, initial_joints=self.config['initial_joints'],
            joint6_offset=0. if self.real else joint6_offset,
        )
        self.scale = self.settings['speed_scale']
        self.tcp_camera = np.asarray(self.settings['tcp_camera'])
        self.controller = CartesianController(self.config['control'])
        self.feedback, self.history = FreshJoints(), deque(maxlen=240)
        self.guard_status, self.guard_at, self.panel_at = {}, 0., 0.
        self.phase, self.detail = 'idle', ''
        self.phase_at = time.monotonic()
        self.segment = self.active_board = self.plan_id = self.board_result = None
        self.admission = self.mandatory_plan = self.command = self.switch_future = None
        self.switched = False
        self.motion_logs = (directory/'motion.jsonl').open('a', encoding='utf-8', buffering=1)
        self.observation_logs = (directory/'observations.jsonl').open('a', encoding='utf-8', buffering=1)
        self.event_logs = (directory/'queue_events.jsonl').open('a', encoding='utf-8', buffering=1)
        self.feedback_data = (directory/'feedback.csv').open('w', encoding='utf-8', newline='', buffering=1)
        self.feedback_rows = csv.writer(self.feedback_data)
        self.feedback_rows.writerow(['stamp_s', 'phase', 'board_id', *JOINTS, 'x_m', 'y_m', 'z_m',
            'qx', 'qy', 'qz', 'qw', 'normal_distance_m', 'lateral_error_m', 'axis_error_deg'])
        self.directory = directory
        self.trackers = {source: Observations(self.settings) for source in ('global', 'local')}
        self.capture_after = None
        self.began_visit = False
        self.reapproached = set()
        self.retry_target = None
        self.last_state = None
        self.sim = None if self.real else FixedBoards(self.model, self.observation_q, self.settings, self.tcp_camera)
        self.camera = self.global_camera = None
        if self.real:
            from .camera import GlobalCamera, RealSense
            self.camera = RealSense(self, self.settings, lambda *frame: self.on_image('local', *frame))
            self.global_camera = GlobalCamera(self, self.settings, lambda *frame: self.on_image('global', *frame))
            self.global_transform = np.asarray(self.settings['global_camera']['parent_T_camera'])
        else:
            self.create_timer(1./30., self.sim_frame)
        flange = ET.fromstring(description).find("./joint[@name='tcp_joint']/parent").get('link')
        self.scene = Scene(self, self.settings, flange)
        self.planner = Planner(self, self.model, self.config, self.settings, self.scene, self.projection)
        self.order = self.new_order()
        self.switch = self.create_client(ServoCommandType, 'servo_node/switch_command_type')
        self.permit = self.create_client(VisionMotion, 'guard/vision_motion')
        self.disable = self.create_client(SetBool, 'guard/enable')
        self.admit = self.create_client(ExecutePreparedPlan, 'guard/execute_prepared_plan')
        self.heartbeat = self.create_publisher(Float64, 'backend/heartbeat', 1)
        self.jog = self.create_publisher(JointJog, 'servo_node/delta_joint_cmds', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, 'status', qos)
        self.markers = self.create_publisher(MarkerArray, 'visit/markers', qos)
        self.create_subscription(String, 'guard/status', self.on_guard, 1)
        self.create_subscription(Float64, 'panel/heartbeat', self.on_panel, 1)
        self.create_subscription(JointState, 'feedback/joint_states' if self.real else 'commanded_joint_states',
                                 self.on_feedback, 10)
        self.create_service(Trigger, 'start', self.start)
        self.create_service(Trigger, 'stop', self.stop_service)
        self.reset_local()
        self.create_timer(1./self.config['rate'], self.tick)
        self.create_timer(.05, self.prefetch)
        self.create_timer(.1, self.publish_status)
        self.create_timer(.2, self.publish_markers)
        self.summary('awaiting_start', '')

    @property
    def active(self):
        return self.phase not in TERMINAL

    def clock(self):
        return self.get_clock().now().nanoseconds*1e-9

    def projection(self):
        return self.sim.camera if self.sim is not None else self.camera.color_model

    def new_order(self):
        return VisitOrder(self.settings, self.queue_event, self.planner.estimate_joints, self.planner.travel_time)

    def event(self, name, **values):
        self.write(self.motion_logs, event=name, phase=self.phase, **values)

    def queue_event(self, name, **values):
        self.write(self.event_logs, event=name, phase=self.phase, **values)

    def write(self, stream, **values):
        stream.write(json.dumps({'timestamp_s': self.clock(), 'monotonic_s': time.monotonic(), **values},
                                ensure_ascii=False, allow_nan=False)+'\n')

    def stage(self, phase, detail=''):
        self.phase, self.detail, self.phase_at = phase, detail, time.monotonic()
        self.event('phase', board_id=self.order.current, detail=detail)

    def on_guard(self, message):
        self.guard_status, self.guard_at = json.loads(message.data), time.monotonic()
        state = self.guard_status['state']
        if state != self.last_state:
            self.event('guard', state=state, reason=self.guard_status['reason'])
            self.last_state = state
        if self.active and state == 'fault':
            self.stop_tracking('Guard 故障：'+self.guard_status['reason'])
        elif self.active and state == 'idle' and self.plan_id is not None:
            self.stop_tracking('Guard 已取消执行中的轨迹')

    def on_panel(self, message):
        if 0 <= time.time()-message.data <= .4:
            self.panel_at = time.monotonic()

    def on_feedback(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
        if stamp < self.feedback.stamp:
            self.history.clear()
        self.feedback.update(message.name, message.position, stamp)
        if not self.feedback.error and (not self.history or self.history[-1][0] < stamp):
            self.history.append((stamp, self.feedback.q.copy()))

    def actual(self):
        q = self.feedback.get(self.config['feedback_timeout'])
        tolerance = self.config['zero_feedback_tolerance'] if self.real else 0.
        self.model.check_feedback(q, zero_tolerance=tolerance)
        return self.model.planning_joints(q, zero_tolerance=tolerance), self.model.pose(q)

    def sim_frame(self):
        if len(self.history) >= 2:
            stamp, q = self.history[-1]
            self.on_image('global', *self.sim.capture_global(stamp))
            self.on_image('local', *self.sim.capture(stamp, q))

    def camera_pose(self, source, stamp):
        if source == 'global':
            if self.sim is not None:
                return self.sim.global_pose, None
            if self.settings['global_camera']['parent_frame'] == 'base_link':
                return self.global_transform, None
        feedback, gap = joints_at(self.history, stamp, self.settings['max_feedback_gap_s'])
        self.model.check_feedback(feedback, zero_tolerance=self.config['zero_feedback_tolerance'] if self.real else 0.)
        extrinsic = self.global_transform if source == 'global' else self.tcp_camera
        return self.model.transforms(feedback)[0] @ extrinsic, gap

    def on_image(self, source, stamp, observations, rejected):
        tracker = self.trackers[source]
        if stamp <= tracker.last_stamp:
            return
        age = self.clock()-stamp
        try:
            if not 0 <= age <= self.settings['vision_timeout_s']:
                raise ValueError('观测曝光超时')
            transform, gap = self.camera_pose(source, stamp)
        except ValueError as exc:
            self.write(self.observation_logs, source=source, exposure_s=stamp, age_s=age, accepted=False, reason=str(exc))
            return
        boards = [board.in_frame(transform) for board in observations]
        after_capture = self.capture_after is not None and stamp >= self.capture_after
        # The initial global estimate must use frames exposed after the taught pose settles.
        initial_global = self.active and not self.began_visit and source == 'global'
        confirmed = tracker.update(stamp, boards) if after_capture or not initial_global else {}
        if self.active and after_capture and (source == 'global' or self.began_visit):
            seen = set(rejected) | {board.id for board in boards}
            for marker_id in seen:
                if marker_id not in self.order.unconfirmed and marker_id not in self.order.observations:
                    self.queue_event('seen', board_id=marker_id, source=source, exposure_s=stamp)
            self.order.observe(confirmed, seen, source)
        other = self.trackers['local' if source == 'global' else 'global'].boards
        conflicts = {}
        for marker_id, board in confirmed.items():
            peer = other.get(marker_id)
            if peer is None or abs(stamp-peer.stamp) > self.settings['vision_timeout_s']:
                continue
            distance = float(np.linalg.norm(board.center-peer.center))
            angle = angle_deg(board.normal, peer.normal)
            if distance > self.settings['confirm_position_m'] or angle > self.settings['confirm_angle_deg']:
                conflicts[marker_id] = dict(distance_m=distance, angle_deg=angle)
        self.write(self.observation_logs, source=source, exposure_s=stamp, age_s=age, feedback_gap_s=gap,
            accepted=True, rejected=rejected, conflicts=conflicts, confirmed=list(confirmed),
            filtered=[dict(id=b.id, center_m=b.center.tolist(), normal=b.normal.tolist()) for b in confirmed.values()],
            boards=[dict(id=b.id, center_m=b.center.tolist(), normal=b.normal.tolist(), inliers=b.inliers,
                plane_rms_m=b.rms_m, reprojection_px=b.reprojection_px) for b in boards])

    def start(self, _, response):
        try:
            if self.settings['preview']:
                raise ValueError('当前为预览模式')
            if self.active:
                raise ValueError('本轮已经启动')
            if not self.switched or not self.scene.fresh():
                raise ValueError(self.scene.error or '等待 MoveIt、Servo 与规划场景')
            if not self.can_handoff() or not self.admit.service_is_ready():
                raise ValueError('等待 Guard 控制门与停稳确认')
            self.check_health()
            q, _ = self.actual()
            at_observation = np.max(np.abs(q-self.observation_q)) <= .003
            if at_observation and not self.recently_still():
                raise ValueError('等待观察位停稳确认')
        except (ValueError, RuntimeError) as exc:
            response.success, response.message = False, str(exc)
            return response
        self.trackers = {source: Observations(self.settings) for source in ('global', 'local')}
        self.order = self.new_order()
        self.capture_after = None
        self.began_visit = False
        self.reapproached.clear()
        self.retry_target = None
        self.segment = self.active_board = self.plan_id = self.board_result = None
        self.order.anchor(self.observation_q, self.scene.revision)
        if at_observation:
            self.begin_observation()
        else:
            self.stage('observation_plan')
            self.foreground('observe', q, self.observation_q)
        response.success, response.message = self.active, self.detail or STAGES[self.phase]
        return response

    def begin_observation(self):
        if self.capture_after is None:
            self.capture_after = self.clock()
        self.stage('observing')

    def recently_still(self):
        now = self.clock()
        recent = [(stamp, q) for stamp, q in self.history if now-stamp < .35]
        return (len(recent) >= 2 and recent[-1][0]-recent[0][0] >= .27
                and float(np.max(np.ptp(np.array([q for _, q in recent]), axis=0))) <= .003)

    def check_health(self):
        now = time.monotonic()
        if not self.scene.fresh():
            raise ValueError(self.scene.error or 'MoveIt 场景反馈中断')
        if now-self.guard_at > .5:
            raise ValueError('Guard 状态反馈中断')
        if self.real and now-self.panel_at > .7:
            raise ValueError('RViz 操作面板心跳中断')
        if self.real and (not self.camera.source_ok or now-self.camera.received > 1.):
            raise ValueError(self.camera.reason or 'D405 RGB-D 曝光流中断')
        if self.real and not self.began_visit and now-self.global_camera.received > 1.:
            raise ValueError(self.global_camera.reason or '全局相机图像流中断')

    def can_handoff(self):
        state = self.guard_status
        return (state.get('can_plan') and state.get('gate_closed')
                and state.get('state') in ('idle', 'joint_done', 'holding', 'paused')
                and (not state.get('stop_generation') or state.get('stop_confirmed')))

    def foreground(self, kind, start, goal):
        request = PlanRequest(self.order.handoff, self.scene.revision, kind, start.copy(), goal.copy())
        self.mandatory_plan = request
        self.planner.start('foreground', request, self.foreground_done)

    def foreground_done(self, request, segment, reason):
        if self.mandatory_plan is not request or not self.active:
            return
        self.mandatory_plan = None
        if segment is None:
            self.stop_tracking('观察位或撤离规划失败：'+reason)
        else:
            try:
                self.execute(segment)
            except (RuntimeError, ValueError) as exc:
                self.stop_tracking(str(exc))

    def prefetch(self):
        if (self.active and self.scene.fresh() and 'background' not in self.planner.jobs
                and self.planner.motion.service_is_ready() and self.planner.ik.service_is_ready()):
            request = self.order.next_request(self.observation_q, time.monotonic())
            if request is not None:
                self.planner.start('background', request, self.order.complete)

    def execute(self, segment):
        if not self.can_handoff() or not self.admit.service_is_ready():
            raise ValueError('执行前 Guard 尚未交接')
        now = time.monotonic()
        q, _ = self.actual()
        request = segment.request
        if (request.scene != self.scene.revision or now-segment.validated_at > 24.
                or np.max(np.abs(q-request.start_q)) > .005):
            raise ValueError('执行前场景或实测起点已变化')
        packet = ExecutePreparedPlan.Request(guard_epoch=self.guard_status['epoch'],
            stop_generation=self.guard_status['stop_generation'], scene_fingerprint=request.scene,
            start_joints=request.start_q.tolist(), goal_joints=segment.goal_q.tolist(),
            speed_scale=self.scale, trajectory=segment.trajectory)
        self.admission = self.admit.call_async(packet), segment, now
        self.event('dispatch_requested', kind=request.kind, board_id=request.key[1],
                   handoff=request.handoff, from_joints=request.start_q.tolist(), to_joints=segment.goal_q.tolist())

    def accept_execution(self):
        future, segment, started = self.admission
        if time.monotonic()-started > 1.:
            raise ValueError('Guard 交接请求超时')
        if not future.done():
            return
        self.admission = None
        result = future.result()
        if not result.success:
            if (segment.request.kind in ('visit', 'return') and self.can_handoff()
                    and self.guard_status.get('state') != 'fault'):
                self.order.ready.pop(segment.request.key, None)
                self.event('handoff_rejected', reason=result.message, board_id=segment.request.key[1])
                return
            raise ValueError(result.message)
        self.plan_id, self.segment = result.plan_id, segment
        name = segment.request.kind
        if name in ('visit', 'return'):
            self.order.lock(segment, self.scene.revision)
        if name == 'visit':
            self.began_visit = True
            self.active_board = segment
        self.stage(PATH_STAGES[name])

    def after_path(self, q):
        name = self.segment.request.kind
        self.plan_id, self.segment = None, None
        if name in ('observe', 'return'):
            self.begin_observation()
        elif name == 'visit':
            self.reset_local()
            self.local_after = self.clock()
            self.stage('local')
        else:
            self.complete_withdrawal(q)

    def complete_withdrawal(self, q):
        if self.retry_target is None:
            self.order.finish_board(self.board_result)
        else:
            self.order.retry_board(self.retry_target)
            self.retry_target = None
        self.active_board = self.board_result = None
        if np.max(np.abs(q-self.order.anchor_q)) > .005:
            self.event('handoff_anchor_changed', joints=q.tolist())
            self.order.anchor(q, self.scene.revision)
        self.stage('handoff')

    def handoff(self, q):
        if self.phase == 'observing' and time.monotonic()-self.phase_at < self.settings['observation_wait_s']:
            return
        if not self.can_handoff():
            return
        if np.max(np.abs(q-self.order.anchor_q)) > .005:
            self.order.anchor(q, self.scene.revision)
        segment = self.order.select(q, self.scene.revision, time.monotonic())
        if segment is not None:
            self.execute(segment)
            return
        pending = self.order.pending()
        if self.order.request is not None or any(('visit', marker) not in self.order.unreachable for marker in pending):
            self.detail = '等待可执行轨迹'
            return
        if pending:
            self.order.finish_unreachable()
        if not self.order.missing():
            self.stage('complete')
            self.order.invalidate()
            self.planner.cancel()
            self.summary('complete', '')
        elif np.max(np.abs(q-self.observation_q)) > .005 and ('return', None) not in self.order.unreachable:
            self.detail = '等待回观察位的轨迹'
        else:
            self.detail = ''
            if self.phase != 'waiting' or pending:
                self.stage('waiting')
                self.summary('waiting', '')

    def reset_local(self):
        self.controller.reset()
        self.local_ik = self.first_step = self.approved = None
        self.approved_at = self.local_after = self.settle_at = 0.
        self.settle_q = None
        self.hold_requested = False
        self.local_errors = None
        self.reference = None
        self.last_jog = 0.
        self.jog_intervals = []

    def close_local(self, result):
        if self.jog_intervals:
            result.update(command_gap_p95_s=float(np.percentile(self.jog_intervals, 95)),
                          command_gap_max_s=max(self.jog_intervals))
        self.board_result = result
        self.event('board_result', board_id=self.order.current, result=result)
        self.stage('local_stop', result.get('reason', '已到位'))
        self.hold_local()

    def hold_local(self):
        if self.reference is not None:
            self.reference = None
            self.controller.reset()
        self.last_jog = 0.
        state = self.guard_status.get('state', '')
        if self.hold_requested or state in ('holding', 'paused', 'joint_done', 'idle'):
            return
        if not self.permit.service_is_ready():
            raise ValueError('视觉 Guard 运动许可服务断开')
        self.hold_requested = True
        self.command = (self.permit.call_async(VisionMotion.Request(enable=False,
                         stop_generation=self.guard_status['stop_generation'])), time.monotonic())

    def check_local_command(self):
        if self.command is None:
            return False
        command, started = self.command
        if time.monotonic()-started > .7:
            raise ValueError('视觉运动许可响应超时')
        if not command.done():
            return True
        self.command = None
        result = command.result()
        if not result.success and not result.retry:
            raise ValueError(result.message)
        return False

    def local_velocity(self, q, actual, board, age, now):
        if self.reference is None:
            control = self.config['control']
            speed = (control['linear_speed']*self.scale, control['angular_speed']*self.scale)
            acceleration = (self.settings['local_reference_acceleration_mps2'],
                            np.deg2rad(self.settings['local_reference_angular_acceleration_deg_s2']))
            self.reference = LocalReference(actual, now, speed, acceleration, control['max_dt'])
        target = self.reference.update(self.approved, now)
        twist = self.controller.update(target, actual, now=now, target_time=now,
            speed_scale=self.scale, feedforward_active=False, actual_time=self.feedback.stamp)
        twist *= max(0., min(1., (self.settings['vision_timeout_s']-age)/.08))
        camera = self.projection()
        horizon = .15
        current = matrix(actual)
        base_margin = camera.margin(transform_points(np.linalg.inv(current @ self.tcp_camera), board.corners))
        floor = min(base_margin, self.settings['view_margin_px'])
        for angular_scale in (1., .5, 0.):
            candidate = twist.copy()
            candidate[3:] *= angular_scale
            velocity = damped_joint_velocity(q, candidate, self.model, self.config, self.scale)
            limited, _ = limit_joint_velocity(q, velocity, self.model.lower, self.model.upper,
                self.config['joint_acceleration'], margin=self.config['joint_margin'])
            realized = self.model.jacobian(q) @ limited
            predicted = current.copy()
            predicted[:3, 3] += realized[:3]*horizon
            predicted[:3, :3] = Rotation.from_rotvec(realized[3:]*horizon).as_matrix() @ predicted[:3, :3]
            if camera.margin(transform_points(np.linalg.inv(predicted @ self.tcp_camera), board.corners)) >= floor-.05:
                return np.asarray(limited)
        return np.zeros(6)

    def approve_pose(self, q, target, now):
        if self.local_ik is not None:
            future, pose, started = self.local_ik
            if future.done():
                self.local_ik = None
                try:
                    read_ik(future.result(), self.model, self.config, pose)
                    dp, dr = pose_error(target, pose)
                    if np.linalg.norm(dp) <= .004 and np.linalg.norm(dr) <= .035:
                        self.approved, self.approved_at = pose, now
                except (ValueError, RuntimeError) as exc:
                    self.detail = str(exc)
            elif now-started > self.config['ik_timeout']:
                future.cancel()
                self.local_ik = None
        if self.approved is not None:
            dp, dr = pose_error(target, self.approved)
            if (np.linalg.norm(dp) <= self.settings['local_position_deadband_m']
                    and np.linalg.norm(dr) <= np.deg2rad(self.settings['local_angle_deadband_deg'])):
                self.approved_at = now
                return
        if self.local_ik is None and self.planner.ik.service_is_ready():
            self.local_ik = (self.planner.ik.call_async(ik_request(q, target, self.get_clock().now().to_msg())),
                             target, now)

    def start_servo(self, q, velocity, age, now):
        state = self.guard_status
        if self.command is not None:
            return
        if state['state'] == 'prepared':
            if self.first_step is None and self.planner.validity.service_is_ready():
                step = self.model.check_joints(q+velocity/self.config['rate'])
                self.first_step = (self.planner.check_step(step), q.copy(), state['epoch'], now, self.approved.copy())
            if self.first_step is None:
                return
            future, checked, epoch, requested, target = self.first_step
            if not future.done() and now-requested < .2:
                return
            self.first_step = None
            if not future.done():
                future.cancel()
                return
            if epoch != state['epoch'] or np.max(np.abs(checked-q)) > .002 or not np.array_equal(target, self.approved):
                return
            if not future.result().valid:
                self.close_local(dict(status='failed', reason='局部伺服首步碰撞检查失败'))
                return
            deadline = now+min(self.config['command_timeout']*.8, self.settings['vision_timeout_s']-age)
            packet = VisionMotion.Request(enable=True, commit=True, stop_generation=state['stop_generation'],
                preparation_epoch=epoch, valid_until=deadline, checked_joints=checked.tolist())
        elif self.can_handoff():
            self.hold_requested = False
            packet = VisionMotion.Request(enable=True, stop_generation=state['stop_generation'])
        else:
            return
        if self.permit.service_is_ready():
            self.command = self.permit.call_async(packet), now

    def local_tick(self, q, actual, now):
        self.check_local_command()
        board = self.trackers['local'].boards.get(self.order.current)
        timeout = self.settings['vision_timeout_s']
        age = float('inf') if board is None else self.clock()-board.stamp
        state = self.guard_status.get('state')
        if now-self.phase_at > self.settings['local_timeout_s'] or state == 'paused':
            self.close_local(dict(status='failed', reason=self.detail or self.guard_status.get('reason') or '局部对准超时'))
            return
        if board is None or board.stamp <= self.local_after or not 0 <= age < timeout:
            self.detail = '等待当前板的新鲜 RGB-D 观测'
            self.settle_at, self.settle_q = 0., None
            self.hold_local()
            return
        initial = self.active_board.request.board
        if (np.linalg.norm(board.center-initial.center) > self.settings['refine_position_m']
                or angle_deg(board.normal, initial.normal) > self.settings['refine_normal_deg']):
            if board.id in self.reapproached:
                self.close_local(dict(status='failed', reason='重新接近后板位姿仍超出局部修正范围'))
            else:
                self.reapproached.add(board.id)
                self.retry_target = board
                self.close_local(dict(status='retry', reason='精定位偏差超限，撤离后重新接近'))
            return
        rotation = Rotation.from_quat(self.active_board.approach_pose[3:]).as_matrix()
        goal = tcp_goal(board, self.settings['target_distance_m'], tool_x=rotation[:, 0])
        self.approve_pose(q, goal, now)
        if self.approved is None or now-self.approved_at > timeout:
            self.detail = '等待碰撞感知逆解'
            self.hold_local()
            return
        error = self.local_errors = alignment(board, actual)
        reached = (abs(error[0]-self.settings['target_distance_m']) <= self.settings['distance_tolerance_m']
            and error[1] <= self.settings['lateral_tolerance_m'] and error[2] <= self.settings['angle_tolerance_deg'])
        if reached:
            if self.settle_q is None or np.max(np.abs(q-self.settle_q)) > .002:
                self.settle_at, self.settle_q = now, q.copy()
            elif now-self.settle_at >= self.settings['settle_s']:
                self.close_local(dict(status='visited', distance_m=error[0], lateral_m=error[1], axis_deg=error[2]))
                return
        else:
            self.settle_at, self.settle_q = 0., None
        velocity = self.local_velocity(q, actual, board, age, now)
        if state == 'running':
            self.jog.publish(JointJog(header=self.header(), joint_names=JOINTS, velocities=velocity.tolist()))
            if self.last_jog:
                self.jog_intervals.append(now-self.last_jog)
            self.last_jog = now
            self.detail = '连续对准'
        elif not reached:
            self.start_servo(q, velocity, age, now)

    def header(self):
        from std_msgs.msg import Header
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='base_link')

    def tick(self):
        self.heartbeat.publish(Float64(data=time.time()))
        if not self.switched:
            if self.switch_future is None and self.switch.service_is_ready():
                self.switch_future = self.switch.call_async(ServoCommandType.Request(
                    command_type=ServoCommandType.Request.JOINT_JOG))
            elif self.switch_future is not None and self.switch_future.done():
                try:
                    self.switched = self.switch_future.result().success
                except RuntimeError:
                    pass
                self.switch_future = None
        if not self.active:
            return
        try:
            self.check_health()
            q, actual = self.actual()
            if self.admission is not None:
                self.accept_execution()
            elif self.plan_id is not None:
                if self.guard_status.get('plan_id') == self.plan_id and self.guard_status['state'] == 'joint_done':
                    self.after_path(q)
                elif time.monotonic()-self.phase_at > self.config['plan_max_duration']+12.:
                    raise ValueError('关节动作交接或完成超时')
            elif self.phase in ('observing', 'handoff', 'waiting'):
                self.handoff(q)
            elif self.phase == 'local':
                self.local_tick(q, actual, time.monotonic())
            elif self.phase == 'local_stop':
                if time.monotonic()-self.phase_at > 4.:
                    raise ValueError('局部伺服停止确认超时')
                if not self.check_local_command() and self.can_handoff():
                    anchor = self.active_board.goal_q
                    if np.max(np.abs(q-anchor)) <= .003:
                        self.complete_withdrawal(q)
                    else:
                        self.stage('withdraw_plan')
                        self.foreground('withdraw', q, anchor)
        except (ValueError, RuntimeError) as exc:
            self.stop_tracking(str(exc))

    def stop_service(self, _, response):
        self.stop_tracking('操作员停止')
        response.success, response.message = True, '停止请求已提交'
        return response

    def stop_tracking(self, reason):
        running = self.active
        self.order.invalidate()
        self.planner.cancel()
        self.plan_id = self.admission = self.mandatory_plan = self.command = None
        self.reset_local()
        if self.guard_status.get('state') != 'fault' and self.disable.service_is_ready():
            self.disable.call_async(SetBool.Request(data=False))
        if running or self.phase == 'idle':
            self.stage('stopped', reason)
            self.summary('stopped', reason)

    def summary(self, status, reason):
        boards = {}
        for marker_id in self.settings['ids']:
            if marker_id in self.order.finished:
                boards[marker_id] = self.order.finished[marker_id]
            elif marker_id == self.order.current:
                boards[marker_id] = dict(status='interrupted', local_result=self.board_result)
            elif marker_id in self.order.observations:
                boards[marker_id] = dict(status='pending')
            elif marker_id in self.order.unconfirmed:
                boards[marker_id] = dict(status='needs_observation')
            else:
                boards[marker_id] = dict(status='not_seen')
        path = self.directory/'summary.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(status=status, reason=reason, boards=boards),
                                        ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        temporary.replace(path)

    def publish_status(self):
        ready = False
        reason = ''
        try:
            q, pose = self.actual()
            ready = True
            self.feedback_rows.writerow([self.feedback.stamp, self.phase, self.order.current, *self.feedback.q, *pose,
                                         *(self.local_errors or ('', '', ''))])
        except ValueError as exc:
            reason = str(exc)
        pending = ' → '.join(map(str, self.order.ranked())) or '空'
        current = self.order.current if self.order.current is not None else '无'
        message = dict(mode=self.mode, board_visit=True, preview=self.settings['preview'], active=self.active,
            state=STAGES[self.phase], reachability=f'当前 {current}，待访问 {pending}',
            input_detail=self.detail or self.scene.error or (self.camera.reason if self.camera else '')
            or (self.global_camera.reason if self.global_camera else ''),
            feedback_accepted=ready, feedback_error=reason, guard_state=self.guard_status.get('state', 'idle'),
            singularity_level='disabled',
            speed_scale=self.scale, linear_speed_limit_mps=self.config['linear_speed']*self.scale,
            angular_speed_limit_radps=self.config['angular_speed']*self.scale)
        if self.local_errors:
            message['position_error_mm'] = 1000.*float(np.hypot(
                self.local_errors[0]-self.settings['target_distance_m'], self.local_errors[1]))
            message['orientation_error_deg'] = self.local_errors[2]
        if self.reference is not None and ready:
            self.event('local_reference', board_id=self.order.current, reference=self.reference.pose.tolist(),
                       verified_target=self.approved.tolist(), actual=pose.tolist())
        self.status.publish(String(data=json.dumps(message, ensure_ascii=False)))

    def publish_markers(self):
        def marker(name, index, kind, frame='base_link'):
            m = Marker(header=self.header(), ns=name, id=index, type=kind, action=Marker.ADD)
            m.header.frame_id, m.pose.orientation.w = frame, 1.
            m.color.a = 1.
            return m

        def point(xyz):
            return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))

        messages = [Marker(action=Marker.DELETEALL, header=self.header())]
        boards = self.trackers['global'].boards | self.trackers['local'].boards
        for marker_id, b in boards.items():
            arrow = marker('board_normals', marker_id, Marker.ARROW)
            arrow.points = [point(b.center), point(b.center+.055*b.normal)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .004, .008, .012
            arrow.color.r, arrow.color.g = (.18, .9) if marker_id == self.order.current else (.9, .63)
            label = marker('board_ids', marker_id, Marker.TEXT_VIEW_FACING)
            label.pose.position = point(b.center+.025*b.normal)
            label.scale.z, label.text = .024, str(marker_id)
            label.color.r, label.color.g, label.color.b = 1., 1., 1.
            messages.extend((arrow, label))
        tcp = marker('work_tcp', 0, Marker.ARROW, 'tcp_link')
        tcp.points = [point([0., 0., 0.]), point([0., 0., .065])]
        tcp.scale.x, tcp.scale.y, tcp.scale.z, tcp.color.b = .004, .009, .013, 1.
        messages.append(tcp)
        if self.active_board is not None:
            approach = marker('approach', 0, Marker.SPHERE)
            approach.pose.position = point(self.active_board.approach_pose[:3])
            approach.scale.x = approach.scale.y = approach.scale.z = .013
            approach.color.g, approach.color.b = .8, .9
            messages.append(approach)
        if self.segment is not None:
            trajectory = marker('planned_path', 0, Marker.LINE_STRIP)
            trajectory.scale.x, trajectory.color.g, trajectory.color.b = .004, .75, 1.
            points = self.segment.trajectory.points
            q = np.asarray([item.positions for item in points[::max(1, len(points)//150)]])
            trajectory.points = [point(p) for p in self.model.transforms(q)[:, :3, 3]]
            messages.append(trajectory)
        self.markers.publish(MarkerArray(markers=messages))

    def destroy_node(self):
        if self.camera is not None:
            self.camera.close()
            self.global_camera.close()
        self.planner.close()
        for stream in (self.motion_logs, self.observation_logs, self.event_logs, self.feedback_data):
            stream.close()
        return super().destroy_node()


if __name__ == '__main__':
    main(VisitNode)
