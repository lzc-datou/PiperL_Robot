"""Pure MoveIt requests and planning scene checks for the task coordinator."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import time

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, MoveItErrorCodes
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionIK, GetStateValidity
import numpy as np

from scripts.task.common.planning_scene import fingerprint, obstacle_message, snapshot_request
from scripts.task.servo_tracking.core import JOINTS, joint_speed_limits, pose_error
from scripts.task.servo_tracking.joint_motion import REPLAN_LIMIT_ERRORS, joint_plan_request, validate_plan_math
from scripts.task.visual_servo.geometry import matrix
from .coordinator import Segment
from .perception import tcp_goal, transform_points

PREFIX = 'aruco_board_visit/'


def pose_message(pose):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = map(float, pose[:3])
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, pose[3:])
    return msg


def joint_state(request, q):
    # Retain the scene's attached camera and tool geometry.
    request.is_diff = True
    request.joint_state.name = JOINTS
    request.joint_state.position = q.tolist()
    request.joint_state.velocity = [0.]*6


def ik_request(q, pose, stamp):
    request = GetPositionIK.Request()
    data = request.ik_request
    data.group_name, data.ik_link_name, data.avoid_collisions = 'arm', 'tcp_link', True
    joint_state(data.robot_state, q)
    data.pose_stamped.header.frame_id = 'base_link'
    data.pose_stamped.header.stamp, data.pose_stamped.pose = stamp, pose_message(pose)
    data.timeout.nanosec = 40_000_000
    return request


def read_ik(response, model, config, pose):
    if response.error_code.val != MoveItErrorCodes.SUCCESS:
        raise ValueError('目标无可用碰撞感知逆解')
    state = response.solution.joint_state
    if len(state.name) != len(set(state.name)) or len(state.name) != len(state.position):
        raise ValueError('逆解关节格式无效')
    try:
        q = model.check_joints([state.position[state.name.index(name)] for name in JOINTS], config['joint_margin'])
    except (IndexError, TypeError, ValueError) as exc:
        raise ValueError('逆解关节缺失或超限') from exc
    dp, dr = pose_error(pose, model.pose(q))
    if np.linalg.norm(dp) > .002 or np.linalg.norm(dr) > .025:
        raise ValueError('逆解与目标位姿不一致')
    return q


class Scene:
    def __init__(self, node, config, flange_link):
        self.getter = node.create_client(GetPlanningScene, 'get_planning_scene')
        self.setter = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.request = ApplyPlanningScene.Request()
        self.request.scene.is_diff = self.request.scene.robot_state.is_diff = True
        world = config['scene']['objects'] if config['scene']['enabled'] else []
        self.request.scene.world.collision_objects = [obstacle_message(obj, PREFIX) for obj in world]
        for item in config['attached']:
            obj = obstacle_message(item, PREFIX+'attached/')
            self.request.scene.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name='tcp_link', object=obj, touch_links=['tcp_link', flange_link]))
        self.needed_world = {obj.id for obj in self.request.scene.world.collision_objects}
        self.needed_attached = {obj.object.id for obj in self.request.scene.robot_state.attached_collision_objects}
        self.revision = self.initial = ''
        self.received = self.last_poll = 0.
        self.error = ''
        self.pending = None
        self.applying = False
        self.applied = not (self.needed_world or self.needed_attached)
        node.create_timer(.15, self.poll)

    def poll(self):
        if self.error:
            return
        if self.pending is not None:
            if not self.pending.done():
                if time.monotonic()-self.last_poll > 2.:
                    self.error = 'MoveIt 规划场景响应超时'
                return
            try:
                result = self.pending.result()
                if self.applying:
                    if not result.success:
                        raise ValueError('MoveIt 拒绝静态场景或附着碰撞体')
                    self.applied = True
                else:
                    scene = result.scene
                    if (not self.needed_world.issubset({obj.id for obj in scene.world.collision_objects})
                            or not self.needed_attached.issubset({obj.object.id for obj in scene.robot_state.attached_collision_objects})):
                        raise ValueError('规划场景未包含全部台架或工具碰撞体')
                    self.revision = fingerprint(scene)
                    self.initial = self.initial or self.revision
                    self.received = time.monotonic()
                    if self.revision != self.initial:
                        raise ValueError('静态场景发生变化，重新核对场景后启动任务')
            except Exception as exc:
                self.error = str(exc)
            self.pending = None
            self.applying = False
        self.last_poll = time.monotonic()
        if not self.applied:
            if self.setter.service_is_ready():
                self.applying = True
                self.pending = self.setter.call_async(self.request)
        elif self.getter.service_is_ready():
            self.pending = self.getter.call_async(snapshot_request())

    def fresh(self):
        return bool(self.revision and not self.error and time.monotonic()-self.received <= .7)


@dataclass
class Work:
    request: object
    callback: object
    poses: list
    deadline: float
    future: object = None
    stage: str = ''
    goal_q: object = None
    pose: object = None
    trajectory: object = None
    retry: int = 0


class Planner:
    """At most one look-ahead job plus a separate mandatory retreat/observe job."""
    def __init__(self, node, model, config, settings, scene, camera):
        self.node, self.model, self.config, self.settings = node, model, config, settings
        self.scene, self.camera = scene, camera
        self.tcp_camera = np.asarray(settings['tcp_camera'])
        self.travel_speed = joint_speed_limits(config, settings['speed_scale'])
        self.ik = node.create_client(GetPositionIK, 'compute_ik')
        self.motion = node.create_client(GetMotionPlan, 'plan_kinematic_path')
        self.validity = node.create_client(GetStateValidity, 'check_state_validity')
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='aruco_plan_validation')
        self.jobs = {}
        node.create_timer(.02, self.poll)

    def estimate_joints(self, start, board):
        dp, _ = pose_error(tcp_goal(board, self.settings['approach_distance_m']), self.model.pose(start))
        # Estimate unplanned stations. Verified IK replaces this estimate as plans finish.
        travel, *_ = np.linalg.lstsq(self.model.jacobian(start)[:3], dp, rcond=.06)
        margin = self.config['joint_margin']
        return np.clip(start+travel, self.model.lower+margin, self.model.upper-margin)

    def travel_time(self, start, goal):
        return float(np.max(np.abs(goal-start)/self.travel_speed))

    def poses(self, request):
        viable = []
        camera = self.camera()
        if camera is None:
            raise ValueError('缺少当前相机投影模型')
        start = self.model.pose(request.start_q)
        for roll in (0., math.pi/2, -math.pi/2, math.pi):
            approach = tcp_goal(request.board, self.settings['approach_distance_m'], roll)
            target = tcp_goal(request.board, self.settings['target_distance_m'], roll)
            margins = []
            for pose in (approach, target):
                optical = transform_points(np.linalg.inv(matrix(pose) @ self.tcp_camera), request.board.corners)
                margins.append(camera.margin(optical))
            if min(margins) >= self.settings['view_margin_px']:
                _, rotation = pose_error(approach, start)
                viable.append((float(np.linalg.norm(rotation)), -min(margins), approach))
        viable.sort(key=lambda row: row[:2])
        return [pose for _, _, pose in viable]

    def start(self, lane, request, callback):
        if lane in self.jobs:
            raise RuntimeError('当前规划请求仍在处理')
        try:
            if not self.motion.service_is_ready():
                raise ValueError('MoveIt 规划服务尚未就绪')
            if request.board is not None and not self.ik.service_is_ready():
                raise ValueError('MoveIt 逆解服务尚未就绪')
            work = Work(request, callback, self.poses(request) if request.board is not None else [],
                        time.monotonic()+(5. if lane == 'background' else 12.))
            self.jobs[lane] = work
            if request.goal_q is not None:
                work.goal_q = self.model.check_joints(request.goal_q, self.config['joint_margin'])
                self.plan(lane, work)
            else:
                self.next_pose(work)
        except (ValueError, RuntimeError) as exc:
            self.jobs.pop(lane, None)
            callback(request, None, str(exc))

    def next_pose(self, work):
        if not work.poses:
            raise ValueError('未找到兼顾视野、逆解和碰撞的预接近位')
        work.pose = work.poses.pop(0)
        work.retry = 0
        work.stage = 'ik'
        job = ik_request(work.request.start_q, work.pose, self.node.get_clock().now().to_msg())
        work.future = self.ik.call_async(job)

    def plan(self, lane, work):
        scale = self.settings['speed_scale']
        effort = min(1., self.config['planning_time']) if lane == 'background' else self.config['planning_time']
        headroom = .6**work.retry
        request = joint_plan_request(work.request.start_q, work.goal_q, effort,
                                     scale*.8*headroom, scale*.25*headroom)
        joint_state(request.motion_plan_request.start_state, work.request.start_q)
        work.stage, work.future = 'plan', self.motion.call_async(request)

    def poll(self):
        for lane, work in list(self.jobs.items()):
            try:
                if time.monotonic() >= work.deadline:
                    raise ValueError('规划或轨迹校验超时')
                if not self.scene.fresh() or work.request.scene != self.scene.revision:
                    raise ValueError('规划期间静态场景已失效')
                if not work.future.done():
                    continue
                result = work.future.result()
                if work.stage == 'ik':
                    try:
                        work.goal_q = read_ik(result, self.model, self.config, work.pose)
                    except ValueError:
                        self.next_pose(work)
                    else:
                        self.plan(lane, work)
                elif work.stage == 'plan':
                    motion = result.motion_plan_response
                    if motion.error_code.val != MoveItErrorCodes.SUCCESS:
                        if work.poses:
                            self.next_pose(work)
                            continue
                        raise ValueError(f'MoveIt 路径规划失败，错误码 {motion.error_code.val}')
                    work.trajectory = motion.trajectory.joint_trajectory
                    work.stage = 'validate'
                    work.future = self.worker.submit(validate_plan_math, work.trajectory, work.request.start_q,
                        work.goal_q, self.model, self.config, self.settings['speed_scale'])
                else:
                    self.finish(lane, work, Segment(work.request, work.goal_q, work.trajectory,
                        float(result), time.monotonic(), work.pose))
            except Exception as exc:
                if work.stage == 'validate' and str(exc) in REPLAN_LIMIT_ERRORS and work.retry < 2:
                    work.retry += 1
                    self.plan(lane, work)
                    continue
                self.finish(lane, work, None, str(exc))

    def finish(self, lane, work, result, reason=''):
        self.jobs.pop(lane, None)
        if work.future is not None and not work.future.done():
            work.future.cancel()
        work.callback(work.request, result, reason)

    def cancel(self):
        for work in self.jobs.values():
            if work.future is not None and not work.future.done():
                work.future.cancel()
        self.jobs.clear()

    def close(self):
        self.cancel()
        self.worker.shutdown(wait=False, cancel_futures=True)

    def check_step(self, q):
        request = GetStateValidity.Request(group_name='arm')
        joint_state(request.robot_state, q)
        return self.validity.call_async(request)
