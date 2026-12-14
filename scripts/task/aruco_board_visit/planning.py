"""Pure MoveIt requests and planning scene checks for the task coordinator."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from scipy.spatial.transform import Rotation
import math
import time

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, AttachedCollisionObject, MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionIK, GetStateValidity
import numpy as np

from scripts.task.common.planning_scene import fingerprint, obstacle_message, snapshot_request
from scripts.task.servo_tracking.core import JOINTS, joint_speed_limits, pose_error
from scripts.task.servo_tracking.joint_motion import REPLAN_LIMIT_ERRORS, joint_plan_request, validate_plan_math
from scripts.task.visual_servo.geometry import matrix
from .configuration import TABLE_ID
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
        raise ValueError(f'碰撞感知逆解失败，MoveIt 错误码 {response.error_code.val}')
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


def tabletop_contacts(matrix):
    """Preserve the existing ACM and allow only the anchored base to touch the tabletop."""
    table = PREFIX + TABLE_ID
    for name in ('base_link', table):
        if name in matrix.entry_names:
            continue
        defaults = dict(zip(matrix.default_entry_names, matrix.default_entry_values))
        values = [defaults.get(other, defaults.get(name, False)) for other in matrix.entry_names]
        for entry, value in zip(matrix.entry_values, values):
            entry.enabled.append(value)
        matrix.entry_names.append(name)
        matrix.entry_values.append(AllowedCollisionEntry(enabled=[*values, defaults.get(name, False)]))
    index = matrix.entry_names.index(table)
    for i, name in enumerate(matrix.entry_names):
        allow = name == 'base_link'
        matrix.entry_values[i].enabled[index] = allow
        matrix.entry_values[index].enabled[i] = allow
    if table in matrix.default_entry_names:
        matrix.default_entry_values[matrix.default_entry_names.index(table)] = False
    else:
        matrix.default_entry_names.append(table)
        matrix.default_entry_values.append(False)
    return matrix


def verify_box(scene, expected, base_frames):
    obj = next((item for item in scene.world.collision_objects if item.id == expected.id), None)
    if (obj is None or obj.header.frame_id.lstrip('/') not in base_frames
            or len(obj.primitives) != 1 or len(obj.primitive_poses) != 1
            or obj.primitives[0].type != expected.primitives[0].type
            or not np.allclose(obj.primitives[0].dimensions, expected.primitives[0].dimensions, atol=1e-6, rtol=0.)):
        raise ValueError(f'MoveIt 碰撞体 {expected.id} 的坐标系或尺寸与任务配置不一致')
    def placement(pose):
        p, q = pose.position, pose.orientation
        return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])
    origin, rotation = placement(obj.pose)
    offset, local_rotation = placement(obj.primitive_poses[0])
    center, expected_rotation = placement(expected.pose)
    if (np.linalg.norm(origin + rotation.apply(offset) - center) > 1e-6
            or (expected_rotation.inv() * rotation * local_rotation).magnitude() > 1e-6):
        raise ValueError(f'MoveIt 碰撞体 {expected.id} 的位置或方向与任务配置不一致')


def verify_tabletop(scene, expected, base_frames):
    verify_box(scene, expected, base_frames)
    acm = scene.allowed_collision_matrix
    table_index = acm.entry_names.index(expected.id)
    allowed = [name for name, value in zip(acm.entry_names, acm.entry_values[table_index].enabled) if value]
    if allowed != ['base_link'] or dict(zip(acm.default_entry_names, acm.default_entry_values)).get(expected.id):
        raise ValueError('桌面碰撞仅允许固定基座接触')


def board_boxes(board, dimensions, stand, tabletop=None):
    z = board.normal / np.linalg.norm(board.normal)
    x = board.corners[1] - board.corners[0]
    y = np.cross(z, x)
    if np.linalg.norm(y) < 1e-6:
        raise ValueError('板体方向无效')
    y /= np.linalg.norm(y)
    basis = np.column_stack((np.cross(y, z), y, z))
    parts = [('board', dimensions, [0., 0., -dimensions[2]/2])]
    if stand:
        parts.append(('stand', stand['dimensions_m'], stand['offset_m']))
    boxes = [obstacle_message(dict(id=f'{name}_{board.id}', frame_id='base_link', shape='box',
                position_m=(board.center + basis @ offset).tolist(), dimensions_m=list(size),
                orientation_xyzw=Rotation.from_matrix(basis).as_quat().tolist()), PREFIX+'detected/')
            for name, size, offset in parts]

    if tabletop is not None and not stand:
        # CAD envelope for the 70x80 printed kit. The silhouette and rear rib
        # lie between the adhesive face and the rear edge of the foot.
        outward = board.normal.copy()
        outward[2] = 0.
        length = np.linalg.norm(outward)
        if board.center[2] <= tabletop:
            raise ValueError(f'板 {board.id} 的中心不在桌面上方')
        if length < .5:
            # No reliable stand heading. Bound every yaw of the same CAD kit.
            half = math.hypot(.047, .048 + dimensions[2])
            top = board.center[2]+.048
            boxes.append(obstacle_message(dict(id=f'backing_{board.id}', frame_id='base_link',
                shape='box', dimensions_m=[2*half, 2*half, top-tabletop],
                position_m=[*board.center[:2], (top+tabletop)/2],
                orientation_xyzw=[0., 0., 0., 1.]), PREFIX+'detected/'))
            return boxes
        outward /= length
        up = np.array([0., 0., 1.])
        yaw = Rotation.from_matrix(np.column_stack((np.cross(outward, up), outward, up)))
        thickness = dimensions[2]
        for part, width, front, rear, top in (
                ('foot', .094, .032, .048+thickness, tabletop+.007),
                ('backing', .086, 0., .034+thickness, board.center[2]+.048)):
            center = board.center + (front-rear)/2*outward
            center[2] = (top+tabletop)/2
            boxes.append(obstacle_message(dict(id=f'{part}_{board.id}', frame_id='base_link',
                shape='box', dimensions_m=[width, front+rear, top-tabletop],
                position_m=center.tolist(), orientation_xyzw=yaw.as_quat().tolist()), PREFIX+'detected/'))
    return boxes


def unaffected_fingerprint(scene, changing):
    objects = list(scene.world.collision_objects)
    try:
        scene.world.collision_objects = [obj for obj in objects if obj.id not in changing]
        return fingerprint(scene)
    finally:
        scene.world.collision_objects = objects


class Scene:
    def __init__(self, node, config, robot):
        flange_link = robot.find("./joint[@name='tcp_joint']/parent").get("link")
        self.base_frames = {'base_link'}
        # MoveIt returns objects in its planning frame (world in the PiPER-L URDF).
        mount = robot.find("./joint[@type='fixed']/child[@link='base_link']/..")
        if mount is not None:
            origin = mount.find('origin')
            if origin is None or all(float(v) == 0. for key in ('xyz', 'rpy') for v in origin.get(key, '').split()):
                self.base_frames.add(mount.find('parent').get('link'))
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
        self.table = next(obj for obj in self.request.scene.world.collision_objects if obj.id == PREFIX + TABLE_ID)
        self.needed_world = {obj.id for obj in self.request.scene.world.collision_objects}
        self.needed_attached = {obj.object.id for obj in self.request.scene.robot_state.attached_collision_objects}
        self.revision = self.initial = ''
        self.received = self.last_poll = 0.
        self.error = ''
        self.board_dims = config.get('board_dimensions_m')
        self.kit_table = config['tabletop_z_m'] if config.get('printed_table_stands') else None
        self.stands = {int(k): v for k, v in config.get('stand_templates', {}).items()}
        self.installed = {}
        self.changes = {}
        self.change_versions = {}
        self.write_requested = self.readback = False
        self.change_since = 0.
        self.snapshot = None
        self.pending = None
        self.applying = False
        self.applied = False
        self.have_matrix = False
        node.create_timer(.15, self.poll)

    def sync_boards(self, order):
        if self.changes:
            return True
        if self.board_dims is None:
            return False
        versions = {k: v for k, v in order.versions.items() if v != self.installed.get(k)}
        if not versions:
            return False
        self.changes = {obj.id: obj for k in versions for obj in
                        board_boxes(order.goals[k], self.board_dims, self.stands.get(k), self.kit_table)}
        self.change_versions = versions
        self.base_hash = unaffected_fingerprint(self.snapshot, self.changes)
        self.write_requested = True
        self.change_since = time.monotonic()
        return True

    def poll(self):
        if self.changes and time.monotonic()-self.change_since > 4.:
            self.error = '板体碰撞场景更新超时'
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
                    if self.changes and not self.write_requested:
                        self.readback = True
                    self.applied = True
                elif not self.have_matrix:
                    self.request.scene.allowed_collision_matrix = tabletop_contacts(result.scene.allowed_collision_matrix)
                    self.have_matrix = True
                else:
                    scene = result.scene
                    if (not self.needed_world.issubset({obj.id for obj in scene.world.collision_objects})
                            or not self.needed_attached.issubset({obj.object.id for obj in scene.robot_state.attached_collision_objects})):
                        raise ValueError('规划场景未包含全部台架或工具碰撞体')
                    self.revision = fingerprint(scene)
                    self.snapshot = scene
                    if self.readback:
                        if unaffected_fingerprint(scene, self.changes) != self.base_hash:
                            raise ValueError('更新板体期间其他碰撞场景发生变化')
                        for expected in self.changes.values():
                            verify_box(scene, expected, self.base_frames)
                        self.installed.update(self.change_versions)
                        self.changes.clear()
                        self.readback = False
                        self.initial = self.revision
                    if not self.initial:
                        verify_tabletop(scene, self.table, self.base_frames)
                        self.initial = self.revision
                    self.received = time.monotonic()
                    if self.revision != self.initial:
                        raise ValueError('静态场景发生变化，重新核对场景后启动任务')
            except Exception as exc:
                self.error = str(exc)
            self.pending = None
            self.applying = False
        self.last_poll = time.monotonic()
        if self.error:
            return
        if self.write_requested:
            if self.setter.service_is_ready():
                request = ApplyPlanningScene.Request()
                request.scene.is_diff = request.scene.robot_state.is_diff = True
                request.scene.world.collision_objects = list(self.changes.values())
                self.applying = True
                self.write_requested = False
                self.pending = self.setter.call_async(request)
        elif self.have_matrix and not self.applied:
            if self.setter.service_is_ready():
                self.applying = True
                self.pending = self.setter.call_async(self.request)
        elif self.getter.service_is_ready():
            self.pending = self.getter.call_async(snapshot_request())

    def fresh(self):
        return bool(self.revision and not self.changes and not self.error and time.monotonic()-self.received <= .7)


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
        self.cartesian = node.create_client(GetCartesianPath, 'compute_cartesian_path')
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
        for index in range(16):
            roll = index * math.pi/8
            approach = tcp_goal(request.board, self.settings['approach_distance_m'], roll)
            target = tcp_goal(request.board, self.settings['visual_handoff_m'], roll)
            margins = []
            for pose in (approach, target):
                optical = transform_points(np.linalg.inv(matrix(pose) @ self.tcp_camera), request.board.corners)
                margins.append(camera.margin(optical))
            if min(margins) >= self.settings['view_margin_px']:
                _, rotation = pose_error(approach, start)
                viable.append((float(np.linalg.norm(rotation)), -min(margins), approach))
        if not viable:
            raise ValueError('预接近或跟踪位的码角全部未通过相机视野边距检查')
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
                if request.ik_seed is not None:
                    # Revalidate the previously successful branch in the current scene.
                    previous = self.model.pose(request.ik_seed)
                    nearest = min(work.poses, key=lambda p: np.linalg.norm(pose_error(p, previous)[1]))
                    work.poses.insert(0, nearest)
                self.next_pose(work, request.ik_seed)
        except (ValueError, RuntimeError) as exc:
            self.jobs.pop(lane, None)
            callback(request, None, str(exc))

    def next_pose(self, work, seed=None):
        if not work.poses:
            raise ValueError('未找到兼顾视野、逆解和碰撞的预接近位')
        work.pose = work.poses.pop(0)
        work.retry = 0
        work.stage = 'ik'
        job = ik_request(work.request.start_q if seed is None else seed, work.pose, self.node.get_clock().now().to_msg())
        work.future = self.ik.call_async(job)

    def check_local_path(self, q, pose):
        msg = GetCartesianPath.Request(group_name='arm', link_name='tcp_link', avoid_collisions=True,
                                       max_step=.002, revolute_jump_threshold=.12)
        msg.header.frame_id = 'base_link'
        joint_state(msg.start_state, q)
        msg.waypoints = [pose_message(pose)]
        return self.cartesian.call_async(msg)

    def straight(self, request, pose, callback):
        if not self.cartesian.service_is_ready():
            raise ValueError('笛卡尔路径服务未就绪')
        scale = min(self.settings['stroke_scale_limit'], self.settings['speed_scale'])
        msg = GetCartesianPath.Request(group_name='arm', link_name='tcp_link', avoid_collisions=True,
            max_step=.002, revolute_jump_threshold=.12, max_velocity_scaling_factor=self.settings['stroke_velocity_factor']*scale,
            max_acceleration_scaling_factor=self.settings['stroke_acceleration_factor']*scale)
        msg.header.frame_id = 'base_link'
        joint_state(msg.start_state, request.start_q)
        msg.waypoints = [pose_message(pose)]
        work = Work(request, callback, [], time.monotonic()+5., pose=pose, stage='straight')
        work.future = self.cartesian.call_async(msg)
        self.jobs['foreground'] = work

    def plan(self, lane, work):
        scale = self.settings['speed_scale']
        effort = min(1., self.config['planning_time']) if lane == 'background' else self.config['planning_time']
        headroom = .6**work.retry
        request = joint_plan_request(work.request.start_q, work.goal_q, effort,
                                     scale*self.settings['transfer_velocity_factor']*headroom,
                                     scale*self.settings['transfer_acceleration_factor']*headroom)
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
                if work.stage == 'straight':
                    if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 1.0 or not np.isfinite(result.fraction):
                        raise ValueError(f'末段直线路径未全部通过碰撞与可达性检查，完成比例 {result.fraction:.3f}')
                    work.trajectory = result.solution.joint_trajectory
                    names = list(work.trajectory.joint_names)
                    if set(names) != set(JOINTS) or not work.trajectory.points:
                        raise ValueError('末段轨迹缺少关节点')
                    final = work.trajectory.points[-1].positions
                    work.goal_q = self.model.check_joints([final[names.index(n)] for n in JOINTS], self.config['joint_margin'])
                    dp, dr = pose_error(work.pose, self.model.pose(work.goal_q))
                    if np.linalg.norm(dp) > .002 or np.linalg.norm(dr) > .025:
                        raise ValueError('末段轨迹未到达指定位姿')
                    work.stage = 'validate'
                    work.future = self.worker.submit(validate_plan_math, work.trajectory, work.request.start_q,
                        work.goal_q, self.model, self.config, self.settings['speed_scale'])
                elif work.stage == 'ik':
                    try:
                        work.goal_q = read_ik(result, self.model, self.config, work.pose)
                    except ValueError as exc:
                        if not work.poses:
                            raise ValueError(f'视野合格的预接近候选均未通过逆解校验；最后一次：{exc}') from exc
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
                if work.request.kind != 'advance' and work.stage == 'validate' and str(exc) in REPLAN_LIMIT_ERRORS and work.retry < 2:
                    work.retry += 1
                    self.plan(lane, work)
                    continue
                self.finish(lane, work, None, str(exc))

    def finish(self, lane, work, result, reason=''):
        self.jobs.pop(lane, None)
        if work.future is not None and not work.future.done():
            work.future.cancel()
        work.callback(work.request, result, reason)

    def cancel(self, lane=None):
        lanes = list(self.jobs) if lane is None else [lane]
        for name in lanes:
            work = self.jobs.pop(name, None)
            if work is None:
                continue
            if work.future is not None and not work.future.done():
                work.future.cancel()

    def close(self):
        self.cancel()
        self.worker.shutdown(wait=False, cancel_futures=True)

    def check_step(self, q):
        request = GetStateValidity.Request(group_name='arm')
        joint_state(request.robot_state, q)
        return self.validity.call_async(request)
