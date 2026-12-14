"""Guarded execution of the four-board tour on the existing Servo stack."""
from collections import Counter, deque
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

from scripts.task.common.target_observation import base_observation
from scripts.task.servo_tracking.cartesian_control import CartesianController, DirectPBVS
from scripts.task.servo_tracking.core import JOINTS, FreshJoints, RobotModel, damped_joint_velocity, joint_speed_limits, moving_reference_velocity, load_config, pose_error
from scripts.task.servo_tracking.node import main
from scripts.task.visual_servo.geometry import matrix
from scripts.tools.gamepad_control.motion import limit_joint_velocity
from .configuration import check_observation
from .coordinator import PlanRequest, VisitOrder
from .perception import (Board, Observations, alignment, angle_deg, joints_at,
                         tcp_goal, transform_points)
from .planning import Planner, Scene
from .simulation import FixedBoards

class MissingLock(ValueError):
    pass


class MovedLock(ValueError):
    pass


TERMINAL = ('idle', 'complete', 'stopped')
PATH_STAGES = {'observe': 'observation_move', 'visit': 'approach', 'return': 'return_move', 'advance': 'advance'}
STAGES = {
    'advance': '锁定后直线推进', 'stroke_plan': '校验直线路径',
    'idle': '待启动', 'observation_plan': '规划到观察位', 'observation_move': '前往观察位',
    'observing': '观察位采样', 'handoff': '板间交接', 'approach': '预接近',
    'local': '局部视觉对准', 'local_stop': '确认停稳',
    'return_move': '返回观察位',
    'complete': '本轮结束', 'stopped': '已停止',
}


def prefetch_distance(speed, latency, acceleration):
    return speed*latency + speed**2/(2*acceleration) + .008


def local_waypoint(actual, goal, reach=.040):
    """Limit the reach of each IK request from the measured work TCP."""
    dp, dr = pose_error(goal, actual)
    fraction = min(1., reach/max(np.linalg.norm(dp), 1e-12),
                   np.deg2rad(5.)/max(np.linalg.norm(dr), 1e-12))
    if fraction == 1.:
        return goal
    orientation = Rotation.from_rotvec(fraction*dr)*Rotation.from_quat(actual[3:])
    return np.r_[actual[:3]+fraction*dp, orientation.as_quat()]


def waypoint_on_approach(actual, verified, target):
    """Check that the verified step still lies on the current short approach segment."""
    end = pose_error(target, actual)
    step = pose_error(verified, actual)
    for goal, approved, tolerance in zip(end, step, (.0015, np.deg2rad(.7))):
        length = np.linalg.norm(goal)
        if length <= tolerance:
            if np.linalg.norm(approved) > tolerance:
                return False
            continue
        along = np.dot(approved, goal) / length
        if not 0 <= along <= length or np.linalg.norm(approved - along * goal / length) > tolerance:
            return False
    return True


class StaticBoardReference:
    """Filter a fixed support's goal at exposure rate. Keep live measurements for lock checks."""
    def __init__(self):
        self.filtered = self.goal = self.stamp = None

    def update(self, goal, stamp, cfg):
        if self.stamp is None or stamp-self.stamp > cfg['vision_timeout_s'] or stamp < self.stamp:
            self.filtered, self.goal = goal.copy(), goal.copy()
        elif stamp > self.stamp:
            weight = -np.expm1(-(stamp-self.stamp)/.16)
            delta, turn = pose_error(goal, self.filtered)
            rotation = Rotation.from_rotvec(weight*turn)*Rotation.from_quat(self.filtered[3:])
            self.filtered = np.r_[self.filtered[:3]+weight*delta, rotation.as_quat()]
            delta, turn = pose_error(self.filtered, self.goal)
            if np.linalg.norm(delta) > cfg['local_position_deadband_m']:
                self.goal[:3] = self.filtered[:3]
            if np.linalg.norm(turn) > np.deg2rad(cfg['local_angle_deadband_deg']):
                self.goal[3:] = self.filtered[3:]
        self.stamp = stamp
        return self.goal.copy()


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
        self.scale_limit = self.settings['speed_scale_limit']
        self.scale = self.settings['speed_scale']
        self.tcp_camera = np.asarray(self.settings['tcp_camera'])
        self.velocity_servo = self.config['control']['joint_command_mode'] == 'mit_tracking'
        self.controller = (CartesianController if self.velocity_servo else DirectPBVS)(self.config['control'])
        self.controller.record_linear_trial = True
        self.feedback, self.history = FreshJoints(), deque(maxlen=240)
        self.guard_status, self.guard_at, self.panel_at = {}, 0., 0.
        self.phase, self.detail = 'idle', ''
        self.phase_at = time.monotonic()
        self.pending_dispatch = None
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
            def coarse(stamp, boards, rejected):
                self.on_image('global', stamp, boards, rejected)

            def local(stamp, boards, rejected):
                self.on_image('local', stamp, boards, rejected)

            if self.settings['global_camera'].get('extrinsic_file'):
                self.global_camera = GlobalCamera(self, self.settings, coarse)
                self.global_transform = np.asarray(self.settings['global_camera']['parent_T_camera'])
            self.camera = RealSense(self, self.settings, local, on_coarse=None if self.global_camera else coarse,
                need_coarse=lambda: self.phase not in ('local', 'local_stop', 'stroke_plan', 'advance'))
        else:
            self.create_timer(1./30., self.sim_frame)
        self.scene = Scene(self, self.settings, ET.fromstring(description))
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
        self.create_subscription(Float64, 'speed_scale', self.on_speed, 1)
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
        status = json.loads(message.data)
        if self.active and status['state'] != 'fault' and status['epoch'] < self.guard_status.get('epoch', -1):
            return
        self.guard_status, self.guard_at = status, time.monotonic()
        state = self.guard_status['state']
        if state != self.last_state:
            self.event('guard', state=state, reason=self.guard_status['reason'])
            self.last_state = state
            if state == 'running':
                self.controller.reset()
        if self.active and state == 'fault':
            self.stop_tracking('Guard 故障：'+self.guard_status['reason'])
        elif (self.active and state == 'idle' and self.plan_id is not None
              and status['epoch'] > self.plan_epoch):
            self.stop_tracking('Guard 已取消执行中的轨迹')

    def on_speed(self, message):
        scale = message.data
        if (self.active or self.settings['preview'] or not .1 <= scale <= self.scale_limit
                or scale == self.scale):
            return
        self.scale = self.settings['speed_scale'] = scale
        self.planner.travel_speed = joint_speed_limits(self.config, scale)
        self.event('speed_changed', speed_scale=scale)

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
            if self.global_camera and self.settings['global_camera']['parent_frame'] == 'base_link':
                return self.global_transform, None
        feedback, gap = joints_at(self.history, stamp, self.settings['max_feedback_gap_s'])
        self.model.check_feedback(feedback, zero_tolerance=self.config['zero_feedback_tolerance'] if self.real else 0.)
        extrinsic = self.global_transform if source == 'global' and self.global_camera else self.tcp_camera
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
        confirmed = tracker.update(stamp, boards) if after_capture or not self.active else {}
        if self.active and after_capture and (source == 'global' or self.began_visit
                                              or self.global_camera or self.sim is not None):
            seen = set(rejected) | {board.id for board in boards}
            for marker_id in seen:
                if marker_id not in self.order.unconfirmed and marker_id not in self.order.observations:
                    self.queue_event('seen', board_id=marker_id, source=source, exposure_s=stamp)
            self.order.observe({i: b for i, b in confirmed.items()
                                if tracker.normal_stamps.get(i) == stamp}, seen, source)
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
            geometry_source='depth',
            filtered=[dict(id=b.id, center_m=b.center.tolist(), normal=b.normal.tolist()) for b in confirmed.values()],
            boards=[dict(id=b.id, center_m=b.center.tolist(), normal=b.normal.tolist() if isinstance(b, Board) else None,
                inliers=getattr(b, 'inliers', 0)) for b in boards])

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
        self.scene.installed.clear()
        self.capture_after = self.clock()
        self.began_visit = False
        self.reapproached.clear()
        self.retry_target = None
        self.pending_dispatch = None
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
        self.stage('observing')

    def recently_still(self):
        now = self.clock()
        recent = [(stamp, q) for stamp, q in self.history if now-stamp < .35]
        return (len(recent) >= 2 and recent[-1][0]-recent[0][0] >= .27
                and float(np.max(np.ptp(np.array([q for _, q in recent]), axis=0))) <= .003)

    def check_health(self):
        now = time.monotonic()
        if self.real and self.guard_status.get('hardware_error'):
            raise ValueError(self.guard_status['hardware_error'])
        if not self.scene.fresh() and not (self.scene.changes and not self.scene.error
                and self.phase in ('observing', 'handoff') and self.can_handoff()):
            raise ValueError(self.scene.error or 'MoveIt 场景反馈中断')
        if now-self.guard_at > .5:
            raise ValueError('Guard 状态反馈中断')
        if self.real and now-self.panel_at > .7:
            raise ValueError('RViz 操作面板心跳中断')
        if self.real and (not self.camera.source_ok or now-self.camera.received > 1.):
            raise ValueError(self.camera.reason or 'D405 RGB-D 曝光流中断')
        if self.global_camera and not self.began_visit and now-self.global_camera.received > 1.:
            raise ValueError(self.global_camera.reason or '全局相机图像流中断')

    def can_handoff(self):
        state = self.guard_status
        return (state.get('can_plan') and state.get('gate_closed')
                and state.get('state') in ('idle', 'joint_done', 'holding', 'paused')
                and (not state.get('stop_requested', state.get('stop_generation')) or state.get('stop_confirmed')))

    def foreground(self, kind, start, goal):
        request = PlanRequest(self.order.handoff, self.scene.revision, kind, start.copy(), goal.copy())
        self.mandatory_plan = request
        self.planner.start('foreground', request, self.foreground_done)

    def foreground_done(self, request, segment, reason):
        if self.mandatory_plan is not request or not self.active:
            return
        self.mandatory_plan = None
        if segment is None:
            self.stop_tracking(f'{request.kind} 规划失败：{reason}')
        else:
            # Planning overlaps the Guard's final stop acknowledgement.
            self.pending_dispatch = segment, time.monotonic()

    def dispatch_foreground(self, now):
        segment, since = self.pending_dispatch
        if now-since > 4.:
            raise ValueError(f'{segment.request.kind} 交接超时：{self.guard_status.get("reason", "")}')
        if not self.can_handoff() or not self.admit.service_is_ready():
            self.detail = f'{segment.request.kind} 已规划，等待 Guard 交接'
            return
        self.pending_dispatch = None
        self.execute(segment)

    def prefetch(self):
        if (self.active and self.order.current is None and self.scene.fresh() and 'background' not in self.planner.jobs
                and self.planner.motion.service_is_ready() and self.planner.ik.service_is_ready()):
            request = self.order.next_request(self.observation_q, time.monotonic())
            if request is not None:
                self.planner.start('background', request, self.order.complete)

    def execute(self, segment):
        if not self.scene.fresh():
            raise ValueError('执行前规划场景已失效')
        if not self.can_handoff() or not self.admit.service_is_ready():
            raise ValueError('执行前 Guard 尚未交接')
        now = time.monotonic()
        q, _ = self.actual()
        request = segment.request
        if request.kind == 'advance' and not self.lock_ready(now):
            if self.phase == 'stroke_plan':
                self.pending_dispatch = segment, now
            return
        if (request.scene != self.scene.revision or now-segment.validated_at > 24.
                or np.max(np.abs(q-request.start_q)) > .005):
            raise ValueError('执行前场景或实测起点已变化')
        packet = ExecutePreparedPlan.Request(guard_epoch=self.guard_status['epoch'],
            stop_generation=self.guard_status['stop_generation'], scene_fingerprint=request.scene,
            start_joints=request.start_q.tolist(), goal_joints=segment.goal_q.tolist(),
            speed_scale=self.scale, trajectory=segment.trajectory)
        self.plan_epoch = packet.guard_epoch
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
                    and result.message in ('交接状态或停止编号已变化', '预规划起点与实测关节不匹配')):
                self.order.ready.pop(segment.request.key, None)
                self.event('handoff_rejected', reason=result.message, board_id=segment.request.key[1])
                return
            raise ValueError(result.message)
        self.plan_id, self.segment = result.plan_id, segment
        if self.guard_status['state'] == 'idle' and self.guard_status['epoch'] > self.plan_epoch:
            raise ValueError('Guard 已取消执行中的轨迹')
        name = segment.request.kind
        if name in ('visit', 'return'):
            self.planner.cancel('background')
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
            self.activity_at = time.monotonic()
            self.stage('local')
        elif name == 'advance':
            actual = self.model.pose(q)
            distance, lateral, angle = alignment(self.locked, actual)
            reached = (abs(distance-self.settings['target_distance_m']) <= self.settings['distance_tolerance_m']
                       and lateral <= self.settings['lateral_tolerance_m'] and angle <= self.settings['angle_tolerance_deg'])
            self.board_result = dict(status='visited' if reached else 'failed', distance_m=distance,
                                     lateral_m=lateral, axis_deg=angle)
            if not reached:
                self.board_result['reason'] = '锁定段终点实测误差超限'
            self.event('board_result', board_id=self.locked.id, result=self.board_result)
            self.order.update_goal(self.locked, 'local', 'locked_geometry')
            self.finish_visit(q)

    def stroke(self, kind, q, pose):
        request = PlanRequest(self.order.handoff, self.scene.revision, kind, q.copy())
        self.mandatory_plan = request
        self.stage('stroke_plan', kind)
        self.planner.straight(request, pose, self.foreground_done)

    def verify_lock(self, require_visible):
        tracker = self.trackers['local']
        board = tracker.boards.get(self.order.current)
        fresh = (board is not None and 0 <= self.clock()-board.stamp <= self.settings['vision_timeout_s']
                 and tracker.stable_depth(board, self.local_after))
        if fresh:
            if (np.linalg.norm(board.center-self.locked.center) > self.settings['lateral_tolerance_m']
                    or angle_deg(board.normal, self.locked.normal) > self.settings['angle_tolerance_deg']):
                raise MovedLock('锁定后目标发生位移')
        elif require_visible:
            raise MissingLock('末段下发前缺少新鲜的 RGB-D 锁定观测')

    def lock_ready(self, now):
        try:
            self.verify_lock(require_visible=True)
        except MissingLock:
            if self.lock_wait_since is None:
                self.lock_wait_since = now
                self.event('lock_wait', board_id=self.order.current)
            if now-self.lock_wait_since >= self.settings['reacquire_timeout_s']:
                raise ValueError('末段停稳等待新鲜 RGB-D 观测超时')
            return False
        except MovedLock:
            self.pending_dispatch = None
            self.reset_local()
            self.local_after = self.clock()
            self.stage('local', '锁定目标已移动，重新对准')
            return False
        self.lock_wait_since = None
        return True

    def begin_advance(self, q, actual):
        board = self.trackers['local'].boards.get(self.order.current)
        if (board is None or self.clock()-board.stamp > self.settings['vision_timeout_s']
                or not self.trackers['local'].stable_depth(board, self.local_after)):
            raise ValueError('交接停稳时缺少稳定 RGB-D 观测')
        delta, lateral, angle = alignment(board, actual)
        travel = delta-self.settings['target_distance_m']
        if (not 0 < travel <= .050000001 or lateral > self.settings['lateral_tolerance_m']
                or angle > self.settings['angle_tolerance_deg']
                or np.linalg.norm(board.center-self.locked.center) > self.settings['lateral_tolerance_m']
                or angle_deg(board.normal, self.locked.normal) > self.settings['angle_tolerance_deg']):
            raise ValueError('目标或工具在锁定交接期间发生变化')
        self.locked = board
        goal = actual.copy()
        goal[:3] -= travel*board.normal
        self.event('lock_target', board_id=board.id, center_m=board.center.tolist(), normal=board.normal.tolist(),
                   exposure_s=board.stamp, travel_m=travel, target_pose=goal.tolist())
        self.stroke('advance', q, goal)

    def finish_visit(self, q):
        if self.retry_target is None:
            self.order.finish_board(self.board_result)
        else:
            self.order.retry_board(self.retry_target)
            self.retry_target = None
        self.active_board = self.board_result = None
        self.planner.cancel('background')
        self.order.anchor(q, self.scene.revision)
        self.stage('handoff')

    def handoff(self, q):
        if self.phase == 'observing' and not self.order.pending() and time.monotonic()-self.phase_at < self.settings['observation_wait_s']:
            return
        if not self.can_handoff():
            return
        if self.scene.sync_boards(self.order):
            self.planner.cancel('background')
            self.order.request = None
            self.detail = '等待 MoveIt 确认板体碰撞几何'
            return
        if self.scene.revision != self.order.scene or np.max(np.abs(q-self.order.anchor_q)) > .005:
            self.planner.cancel('background')
            self.order.anchor(q, self.scene.revision)
        segment = self.order.select(q, self.scene.revision, time.monotonic())
        if segment is not None:
            self.execute(segment)
            return
        pending = self.order.pending()
        if self.order.request is not None or any(('visit', marker) not in self.order.unreachable for marker in pending):
            self.detail = '等待可执行轨迹'
            return
        missing = self.order.missing()
        if (missing and np.max(np.abs(q-self.observation_q)) > .005
                and ('return', None) not in self.order.unreachable):
            self.detail = '规划返回观察位，沿途继续检测'
            return
        self.order.finish_unreachable()
        failed = [i for i, item in self.order.finished.items() if item['status'] == 'failed']
        detail = f'未确认 {missing}，访问失败 {failed}' if missing or failed else ''
        self.stage('complete', detail)
        self.order.invalidate()
        self.planner.cancel()
        self.summary('partial' if missing or failed else 'complete', detail)

    def reset_local(self):
        self.controller.reset()
        self.local_ik = self.first_step = self.approved = None
        self.approved_at = self.local_after = self.settle_at = 0.
        self.settle_q = None
        self.hold_requested = False
        self.enable_generation = None
        self.locked = self.lock_wait_since = None
        self.approved_goal = self.carry_since = None
        self.refined = self.refine_since = None
        self.last_visual_at = self.progress_at = time.monotonic()
        self.best_error = float('inf')
        self.local_errors = None
        self.zero_reason = None
        self.ik_reason = ''
        self.ik_results = Counter()
        self.goal_pose = None
        self.static_reference = StaticBoardReference()
        self.path_joints = None
        self.path_scene = None
        self.wait_since = None
        self.phase_times = Counter()
        self.command_exposure = None
        self.activity = 'guard'
        self.activity_at = time.monotonic()
        self.last_jog = 0.
        self.jog_intervals = []

    def close_local(self, result):
        if self.jog_intervals:
            result.update(command_gap_p95_s=float(np.percentile(self.jog_intervals, 95)),
                          command_gap_max_s=max(self.jog_intervals))
        self.account_activity('done', time.monotonic())
        result['local_seconds'] = dict(self.phase_times)
        result['ik_results'] = dict(self.ik_results)
        self.board_result = result
        self.event('visual_handoff' if result['status'] == 'locked' else 'board_result',
                   board_id=self.order.current, result=result)
        self.stage('local_stop', result.get('reason', '已到位'))
        self.hold_local()

    def hold_local(self):
        self.controller.reset()
        self.approved = None
        if self.first_step is not None:
            self.first_step[0].cancel()
            self.first_step = None
        if self.local_ik is not None:
            self.local_ik[0].cancel()
            self.local_ik = None
        self.last_jog = 0.
        state = self.guard_status.get('state', '')
        if self.command is not None:
            return
        if self.enable_generation is not None and self.guard_status['stop_generation'] > self.enable_generation:
            self.enable_generation = None
            self.hold_requested = False
        if self.hold_requested or (self.enable_generation is None and state in ('holding', 'paused', 'joint_done', 'idle')):
            return
        if not self.permit.service_is_ready():
            raise ValueError('视觉 Guard 运动许可服务断开')
        if self.phase == 'local':
            self.event('local_hold', board_id=self.order.current, reason=self.detail)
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
        if result.retry:
            if self.hold_requested:
                self.hold_requested = False
            else:
                self.enable_generation = None
        if not result.success and not result.retry:
            raise ValueError(result.message)
        return False

    def local_velocity(self, q, actual, board, age, now):
        scale = self.scale
        if getattr(self, 'velocity_servo', False):
            # A newly approved waypoint is a fixed destination, even after a path handover.
            twist = self.controller.update(self.approved, actual, now, now, scale,
                                           actual_time=self.feedback.stamp, feedforward_active=False)
        else:
            remaining = [np.linalg.norm(e) for e in pose_error(self.approved, actual)]
            twist = self.controller.update(self.approved, actual, now, now, scale,
                actual_time=self.feedback.stamp, remaining=remaining, reaction_s=self.config['command_timeout'])
        # Fade only when exposure expiry is closer than the commanded stopping time.
        available = max(0., self.settings['vision_timeout_s']-age)
        for axis, acceleration in ((slice(0, 3), 'linear_acceleration'), (slice(3, 6), 'angular_acceleration')):
            magnitude = np.linalg.norm(twist[axis])
            twist[axis] *= min(1., self.config['control'][acceleration]*available/max(magnitude, 1e-12))
        camera = self.projection()
        horizon = .15
        current = matrix(actual)
        base_margin = camera.margin(transform_points(np.linalg.inv(current @ self.tcp_camera), board.corners))
        floor = min(base_margin, self.settings['view_margin_px'])
        self.velocity_reason = '控制器或关节限速输出零速'
        for angular_scale in (1., .5, 0.):
            candidate = twist.copy()
            candidate[3:] *= angular_scale
            velocity = damped_joint_velocity(q, candidate, self.model, self.config, scale)
            if getattr(self, 'velocity_servo', False):
                velocity = moving_reference_velocity(velocity, np.zeros(6), self.model.jacobian(q),
                    self.approved, actual, self.config, scale, predicted_goal=self.approved)
            limited, _ = limit_joint_velocity(q, velocity, self.model.lower, self.model.upper,
                self.config['joint_acceleration'], margin=self.config['joint_margin'])
            limited = np.asarray(limited, dtype=float)
            stop_time = np.max(np.abs(limited))/self.config['joint_acceleration']
            stop_q = q+limited*(self.config['command_timeout']+.5*stop_time)
            if np.min(np.max(np.abs(self.path_joints-stop_q), axis=1)) > .035:
                self.velocity_reason = '预计制动位置偏离已校验路径'
                continue
            realized = self.model.jacobian(q) @ limited
            predicted = current.copy()
            predicted[:3, 3] += realized[:3]*horizon
            predicted[:3, :3] = Rotation.from_rotvec(realized[3:]*horizon).as_matrix() @ predicted[:3, :3]
            if camera.margin(transform_points(np.linalg.inv(predicted @ self.tcp_camera), board.corners)) >= floor-.05:
                return limited
        self.velocity_reason = '预测码框超出视野余量'
        return np.zeros(6)

    def account_activity(self, activity, now):
        self.phase_times[self.activity] += max(0., now-self.activity_at)
        self.activity, self.activity_at = activity, now

    def wait_local(self, activity, now, elapsed):
        self.account_activity(activity, now)
        self.settle_at, self.settle_q = 0., None
        self.controller.reset()
        state = self.guard_status.get('state')
        if elapsed < self.settings['vision_hold_s'] and state != 'opening':
            if state == 'running':
                self.jog.publish(JointJog(header=self.header(), joint_names=JOINTS, velocities=[0.]*6))
            return
        self.hold_local()

    def usable_path(self, actual, q, target, pose, joints):
        dp, dr = pose_error(target, pose)
        at_target = (np.linalg.norm(dp) <= self.settings['local_position_deadband_m']
                     and np.linalg.norm(dr) <= np.deg2rad(self.settings['local_angle_deadband_deg']))
        near_branch = np.min(np.max(np.abs(joints-q), axis=1)) <= .035
        return near_branch and (at_target or waypoint_on_approach(actual, pose, target)), at_target

    def approve_pose(self, q, target, now, actual=None):
        actual = self.model.pose(q) if actual is None else actual
        acceleration = self.config['control']['linear_acceleration']
        commanded = self.controller.last_command_twist
        speed = np.linalg.norm(commanded[:3]) if commanded is not None else 0.
        measured = self.controller.measured_velocity
        if measured is not None:
            speed = max(speed, np.linalg.norm(measured[:3]))
        latency = self.config['ik_timeout']+self.config['command_timeout']
        trigger = prefetch_distance(speed, latency, acceleration)
        reach = min(.12, max(.04, 1.5*trigger))
        if self.local_ik is not None:
            future, pose, started, revision, planned_goal = self.local_ik
            if future.done() or now-started > self.config['ik_timeout']:
                self.local_ik = None
                try:
                    if not future.done():
                        future.cancel()
                        raise ValueError('步进路径校验超时')
                    result = future.result()
                    if result.error_code.val != 1 or result.fraction != 1. or revision != self.scene.revision:
                        raise ValueError('局部路径未全部通过当前场景校验')
                    trajectory = result.solution.joint_trajectory
                    indices = [list(trajectory.joint_names).index(j) for j in JOINTS]
                    path = np.array([self.model.check_joints(np.asarray(p.positions)[indices],
                                     self.config['joint_margin']) for p in trajectory.points])
                    if not len(path) or np.max(np.abs(np.diff(path, axis=0)), initial=0.) > .12:
                        raise ValueError('局部路径缺失或关节跳变')
                    dp, dr = pose_error(pose, self.model.pose(path[-1]))
                    if np.linalg.norm(dp) > .002 or np.linalg.norm(dr) > .025:
                        raise ValueError('局部路径末点误差超限')
                    usable, _ = self.usable_path(actual, q, target, pose, path)
                    if usable:
                        self.approved, self.path_joints, self.path_scene = pose, path, revision
                        self.approved_goal, self.carry_since = planned_goal, None
                        self.approved_at, self.ik_reason = now, ''
                        self.ik_results['approved'] += 1
                    else:
                        self.ik_results['superseded'] += 1
                    self.event('local_path_checked', board_id=self.order.current, scene=revision,
                               usable=bool(usable), samples=len(path), latency_s=now-started, trigger_m=trigger)
                except (ValueError, RuntimeError, IndexError) as exc:
                    self.approved, self.ik_reason = None, str(exc)
                    self.ik_results[self.ik_reason] += 1
                    self.hold_local()
                    return
        if self.approved is not None:
            usable, close = self.usable_path(actual, q, target, self.approved, self.path_joints)
            if not usable and self.path_scene == self.scene.revision:
                dp, dr = pose_error(target, self.approved_goal)
                step = self.approved[:3]-actual[:3]
                carry = (np.linalg.norm(target[:3]-actual[:3]) > .020
                         and np.linalg.norm(dp) <= .008 and np.linalg.norm(dr) <= np.deg2rad(5.)
                         and np.min(np.max(np.abs(self.path_joints-q), axis=1)) <= .035
                         and step @ (target[:3]-actual[:3]) > 0 and np.linalg.norm(step) > trigger
                         and (self.carry_since is None or now-self.carry_since < self.config['ik_timeout']))
                if carry and self.carry_since is None:
                    self.event('local_path_carry', board_id=self.order.current)
                    self.carry_since = now
                if carry:
                    self.approved_at = now
                else:
                    self.approved = None
            elif self.path_scene != self.scene.revision:
                self.approved = None
            elif close or np.linalg.norm(self.approved[:3]-actual[:3]) > trigger:
                self.approved_at = now
                return
        if self.local_ik is None and self.planner.cartesian.service_is_ready():
            pose = local_waypoint(actual, target, reach)
            self.local_ik = (self.planner.check_local_path(q, pose), pose, now, self.scene.revision, target.copy())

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
        elif self.can_handoff() and (self.enable_generation is None or state['stop_generation'] > self.enable_generation):
            self.hold_requested = False
            packet = VisionMotion.Request(enable=True, stop_generation=state['stop_generation'])
        else:
            return
        if self.permit.service_is_ready():
            self.enable_generation = state['stop_generation']
            self.command = self.permit.call_async(packet), now

    def local_tick(self, q, actual, now):
        self.check_local_command()
        board = self.trackers['local'].boards.get(self.order.current)
        timeout = self.settings['vision_timeout_s']
        age = float('inf') if board is None else self.clock()-board.stamp
        state = self.guard_status.get('state')
        if state == 'paused':
            self.close_local(dict(status='failed', reason=self.guard_status['reason']))
            return
        speed = self.scale*self.config['control']['linear_speed']
        travel = self.settings['approach_distance_m']-self.settings['visual_handoff_m']
        budget = self.settings['local_timeout_s'] + travel/(.5*speed) + self.settings['reacquire_timeout_s']
        if now-self.phase_at > budget:
            self.close_local(dict(status='failed', reason=f'局部对准超时，最后状态：{self.detail}'))
            return
        if now-self.progress_at > self.settings['no_progress_s']:
            self.close_local(dict(status='failed', reason='视觉段无进展：'+self.detail))
            return
        if self.hold_requested:
            self.account_activity('guard', now)
            self.hold_local()
            if self.hold_requested or not self.can_handoff():
                return
        normal_stamp = self.trackers['local'].normal_stamps.get(self.order.current, 0.)
        geometry_age = max(age, self.clock()-normal_stamp)
        if board is None or min(board.stamp, normal_stamp) <= self.local_after or not 0 <= geometry_age < timeout:
            if now-self.last_visual_at > self.settings['reacquire_timeout_s']:
                self.close_local(dict(status='failed', reason='视觉交接前丢板，重捕超时'))
                return
            self.detail = '等待当前板的新鲜观测'
            self.settle_at, self.settle_q = 0., None
            self.wait_local('vision', now, geometry_age)
            return
        self.last_visual_at = now
        initial = self.refined or self.active_board.request.board
        if (np.linalg.norm(board.center-initial.center) > self.settings['refine_position_m']
                or angle_deg(board.normal, initial.normal) > self.settings['refine_normal_deg']):
            if not self.trackers['local'].stable_depth(board, self.local_after):
                self.detail = '等待多帧确认局部位姿变化'
                self.refine_since = self.refine_since or now
                self.wait_local('vision', now, now-self.refine_since)
                return
            if self.refine_since is None:
                self.refine_since = now
                self.event('refinement', board_id=board.id, shift_mm=1000*np.linalg.norm(board.center-initial.center),
                           normal_deg=angle_deg(board.normal, initial.normal))
            roll_x = Rotation.from_quat(self.active_board.approach_pose[3:]).as_matrix()[:, 0]
            corrected = tcp_goal(board, self.settings['visual_handoff_m'], tool_x=roll_x)
            camera = self.projection()
            if camera.margin(transform_points(np.linalg.inv(matrix(corrected) @ self.tcp_camera), board.corners)) >= self.settings['view_margin_px']:
                corrected = local_waypoint(actual, corrected)
                self.approve_pose(q, corrected, now)
                if self.approved is not None:
                    dp, dr = pose_error(corrected, self.approved)
                    if np.linalg.norm(dp) <= .002 and np.linalg.norm(dr) <= .025:
                        self.refined = board
                if self.refined is not board and self.local_ik is not None and now-self.refine_since < self.config['ik_timeout']+.25:
                    self.detail = '等待修正位姿逆解'
                    self.wait_local('ik', now, now-self.refine_since)
                    return
            if self.refined is not board:
                if board.id in self.reapproached:
                    self.close_local(dict(status='failed', reason='精定位变化后无法就地对准'))
                else:
                    self.reapproached.add(board.id)
                    self.retry_target = board
                    self.close_local(dict(status='retry', reason='精定位变化，需要重新预接近'))
                return
        self.refine_since = None
        rotation = Rotation.from_quat(self.active_board.approach_pose[3:]).as_matrix()
        handoff = self.settings['visual_handoff_m']
        terminal = handoff > self.settings['target_distance_m']
        # Aim inside the lock window so a small residual following error
        # cannot leave the TCP just beyond the maximum verified stroke.
        accuracy = self.settings['distance_tolerance_m']
        if getattr(self, 'velocity_servo', False):
            accuracy = min(accuracy, .0005)
        aim = handoff - min(accuracy,
                            (handoff-self.settings['target_distance_m'])/2) if terminal else handoff
        goal = self.static_reference.update(tcp_goal(board, aim, tool_x=rotation[:, 0]), board.stamp, self.settings)
        if board.inliers == 0:
            goal[3:] = actual[3:]
        self.local_errors = alignment(board, actual)
        self.goal_pose = goal
        self.approve_pose(q, goal, now, actual)
        if self.hold_requested:
            return
        if self.approved is None or now-self.approved_at > timeout:
            self.detail = self.ik_reason or '等待步进点碰撞感知逆解'
            self.wait_since = now if self.wait_since is None else self.wait_since
            self.wait_local('ik', now, now-self.wait_since)
            return
        self.wait_since = None
        self.account_activity('motion' if state == 'running' else 'guard', now)
        error = self.local_errors
        gap = abs(error[0]-aim) + error[1] + .10*np.deg2rad(error[2])
        if gap < self.best_error-.001:
            self.best_error, self.progress_at = gap, now
        reached = (abs(error[0]-handoff) <= self.settings['distance_tolerance_m']
            and error[1] <= self.settings['lateral_tolerance_m'] and error[2] <= self.settings['angle_tolerance_deg'])
        handoff_error = float(np.hypot(error[0]-handoff, error[1]))
        if getattr(self, 'velocity_servo', False):
            reached = reached and handoff_error < .001
        if terminal:
            margin = self.projection().margin(transform_points(np.linalg.inv(matrix(actual) @ self.tcp_camera), board.corners))
            reached = (reached and 0 < error[0]-self.settings['target_distance_m'] <= .050000001
                       and margin >= self.settings['view_margin_px'])
        if reached:
            if self.settle_q is None or np.max(np.abs(q-self.settle_q)) > .002:
                self.settle_at, self.settle_q = now, q.copy()
            elif (now-self.settle_at >= self.settings['settle_s'] and
                  (not terminal or self.trackers['local'].stable_depth(board, self.local_after))):
                if terminal:
                    self.locked = board
                self.close_local(dict(status='locked' if terminal else 'visited', handoff_error_mm=1000*handoff_error, distance_m=error[0], lateral_m=error[1], axis_deg=error[2]))
                return
            # Allow the measured joints to settle without chasing a new sub-
            # tolerance pose every exposure. Recheck all live gates on every tick.
            if state == 'running':
                self.controller.reset()
                self.jog.publish(JointJog(header=self.header(), joint_names=JOINTS, velocities=[0.]*6))
            return
        else:
            self.settle_at, self.settle_q = 0., None
        if state != 'running':
            self.controller.reset()  # Each preview begins at rest, as does the first authorized tick.
        velocity = self.local_velocity(q, actual, board, geometry_age, now)
        if state == 'running':
            reason = self.velocity_reason if not np.any(velocity) else None
            if reason != self.zero_reason:
                self.event('local_jog_zero' if reason else 'local_jog_resumed',
                           board_id=board.id, reason=reason, observation_age_s=age)
                self.zero_reason = reason
            self.jog.publish(JointJog(header=self.header(), joint_names=JOINTS, velocities=velocity.tolist()))
            if self.last_jog:
                self.jog_intervals.append(now-self.last_jog)
            self.last_jog = now
            if getattr(self, 'command_exposure', None) != board.stamp:
                self.command_exposure = board.stamp
                self.event('local_command', board_id=board.id, exposure_to_command_s=self.clock()-board.stamp,
                           observation=base_observation(board.id, board.stamp, board.center, board.normal),
                           approved_tcp=self.approved.tolist(), measured_tcp=actual.tolist(),
                           pbvs=getattr(self.controller, 'linear_trial', None))
            self.detail = '连续对准' if board.inliers else '冻结法向，跟踪中心'
        elif not reached:
            self.start_servo(q, velocity, geometry_age, now)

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
            elif self.pending_dispatch is not None:
                self.dispatch_foreground(time.monotonic())
            elif self.plan_id is not None:
                if self.segment.request.kind == 'advance':
                    self.verify_lock(require_visible=False)
                if self.guard_status.get('plan_id') == self.plan_id and self.guard_status['state'] == 'joint_done':
                    self.after_path(q)
                elif time.monotonic()-self.phase_at > self.config['plan_max_duration']+12.:
                    raise ValueError('关节动作交接或完成超时')
            elif self.phase in ('observing', 'handoff'):
                self.handoff(q)
            elif self.phase == 'local':
                self.local_tick(q, actual, time.monotonic())
            elif self.phase == 'local_stop':
                if time.monotonic()-self.phase_at > 4. and (self.lock_wait_since is None or not self.can_handoff()):
                    raise ValueError('局部伺服停止确认超时')
                if self.check_local_command():
                    return
                self.hold_local()
                if self.command is None and self.enable_generation is None and self.can_handoff():
                    if self.locked is not None:
                        if self.lock_ready(time.monotonic()):
                            self.begin_advance(q, actual)
                        return
                    self.finish_visit(q)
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
        self.pending_dispatch = None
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
            input_detail=self.guard_status.get('hardware_error') or self.detail or self.scene.error or (self.camera.reason if self.camera else '')
            or (self.global_camera.reason if self.global_camera else ''),
            feedback_accepted=ready, feedback_error=reason, guard_state=self.guard_status.get('state', 'idle'),
            singularity_level='disabled',
            speed_scale=self.scale, speed_scale_limit=self.scale_limit,
            linear_speed_limit_mps=self.config['control']['linear_speed']*self.scale,
            angular_speed_limit_radps=self.config['control']['angular_speed']*self.scale)
        if self.local_errors:
            message['position_error_mm'] = 1000.*float(np.hypot(
                self.local_errors[0]-self.settings['visual_handoff_m'], self.local_errors[1]))
            message['orientation_error_deg'] = self.local_errors[2]
        if self.phase == 'local' and self.goal_pose is not None and self.approved is not None and ready:
            self.event('local_reference', board_id=self.order.current, reference=self.goal_pose.tolist(),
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
        if self.global_camera is not None:
            self.global_camera.close()
        self.planner.close()
        for stream in (self.motion_logs, self.observation_logs, self.event_logs, self.feedback_data):
            stream.close()
        return super().destroy_node()


if __name__ == '__main__':
    main(VisitNode)
