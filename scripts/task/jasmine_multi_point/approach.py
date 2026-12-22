"""Rank alternative sleeve poses at a locked surface point, before authorization."""

import numpy as np
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import MoveItErrorCodes as Codes
from moveit_msgs.srv import GetPositionIK
from scripts.task.common.ros_context import robot_state
from scripts.task.common.schema import JOINTS
from scripts.task.visual_servo.geometry import matrix
from .targets import HOLD_SECONDS, mouth


def waypoint(name, v, origin, work_T_tcp):
    if v.surface.shape != (3,) or not np.isfinite(v.surface).all():
        raise ValueError('无效的基座系表面点')
    target = origin.copy()
    target[:3, 3] = mouth(v, origin)
    goal = target @ work_T_tcp
    return dict(
        name=name,
        type='pose',
        hold_seconds=HOLD_SECONDS,
        position_m=goal[:3, 3].tolist(),
        orientation_xyzw=Rotation.from_matrix(goal[:3, :3]).as_quat().tolist(),
    )


def orientations(origin):
    """Tilt about a transverse axis, or roll about the sleeve. No change to standoff."""
    yield origin, 0, 0, 0
    for tilt in (6, 12):
        for azimuth in range(0, 360, 45):
            a = np.deg2rad(azimuth)
            axis = np.array([-np.sin(a), np.cos(a), 0.0])
            pose = origin.copy()
            pose[:3, :3] = origin[:3, :3] @ Rotation.from_rotvec(axis * np.deg2rad(tilt)).as_matrix()
            yield pose, tilt, azimuth, 0
    for roll in (-25, 25):
        pose = origin.copy()
        pose[:3, :3] = origin[:3, :3] @ Rotation.from_euler('z', roll, degrees=True).as_matrix()
        yield pose, 0, 0, roll


def crowding(bud, observed, pose):
    # Distance of neighbouring surface samples to the forward part of the tube.
    # This is a preference only. MoveIt checks actual collision geometry.
    penalty = 0.0
    for other in observed:
        if other is bud:
            continue
        local = pose[:3, :3].T @ (other.view.surface - mouth(bud.view, pose))
        radial = max(0.0, np.linalg.norm(local[:2]) - 0.0215)
        axial = max(0.0, local[2], -0.075 - local[2])
        penalty += max(0.0, 0.010 - np.hypot(radial, axial)) / 0.010
    return float(penalty)


class Approaches:
    def __init__(self, c, log, observed, origin, work_T_tcp, q, model):
        self.c, self.log, self.observed = c, log, observed
        self.origin, self.offset, self.q, self.model = origin, work_T_tcp, np.asarray(q), model
        self.service = c.node.create_client(GetPositionIK, '/compute_ik')
        self.records = {}
        self.chosen = {}

    def solve(self, goal):
        c = self.c
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = c.settings['group'], c.settings['tcp_link']
        ik.avoid_collisions = True
        ik.robot_state = robot_state(self.q)
        ik.timeout.nanosec = 40000000
        ik.pose_stamped.header.frame_id = c.settings['frame_id']
        pose = ik.pose_stamped.pose
        pose.position.x, pose.position.y, pose.position.z = goal['position_m']
        r = pose.orientation
        r.x, r.y, r.z, r.w = goal['orientation_xyzw']
        reply = c.call(self.service, request, timeout=2, tick=lambda: c.tick(True))
        code = reply.error_code.val
        if code in (Codes.NO_IK_SOLUTION, Codes.TIMED_OUT, Codes.GOAL_IN_COLLISION):
            return None, code
        if code != Codes.SUCCESS:
            raise RuntimeError(f'逆解服务异常 code={code}')
        js = reply.solution.joint_state
        if len(js.name) != len(js.position) or len(set(js.name)) != len(js.name):
            raise RuntimeError('逆解关节数据无效')
        joints = np.array([js.position[js.name.index(k)] for k in JOINTS])
        c.check_joints(joints)
        actual = self.model.transforms(joints)[0]
        target = matrix(goal['position_m'] + goal['orientation_xyzw'])
        if (
            np.linalg.norm(actual[:3, 3] - target[:3, 3]) > 0.00075
            or Rotation.from_matrix(actual[:3, :3].T @ target[:3, :3]).magnitude() > 0.004
        ):
            raise RuntimeError('逆解与目标位姿不一致')
        return joints, code

    def ranked(self, bud, name):
        rows = []
        self.records[name] = dict(track=bud.view.track, candidates=rows)
        valid = []
        for pose, tilt, azimuth, roll in orientations(self.origin):
            goal = waypoint(name, bud.view, pose, self.offset)
            joints, code = self.solve(goal)
            row = dict(tilt_deg=tilt, azimuth_deg=azimuth, roll_deg=roll, ik_code=code)
            rows.append(row)
            if joints is None:
                continue
            delta = float(np.linalg.norm(joints - self.q))
            nearby = crowding(bud, self.observed, pose)
            cost = delta + 0.012 * tilt + 0.004 * abs(roll) + 0.2 * nearby
            row.update(
                cost=cost,
                joint_distance_rad=delta,
                crowding=nearby,
                axis=pose[:3, 2].tolist(),
                ik_rad=joints.tolist(),
            )
            valid.append((cost, len(rows) - 1, goal, pose))
        self.log.write('approaches.json', self.records)
        print(name, '碰撞检查逆解通过', len(valid), '/', len(rows), flush=True)
        return sorted(valid, key=lambda item: item[0])

    def select(self, name, index, pose):
        self.records[name]['selected_index'] = index
        self.chosen[name] = pose
        row = self.records[name]['candidates'][index]
        self.log.event(
            'approach_selected',
            point=name,
            tilt_deg=row['tilt_deg'],
            azimuth_deg=row['azimuth_deg'],
            roll_deg=row['roll_deg'],
        )
        self.log.write('approaches.json', self.records)


def choose_pair(search, bud, nominal, plan):
    """Only a complete, checked out-and-back pair can win. Never retry a system fault."""
    from .motion import UnplannedPair

    if search is None:
        return plan(nominal)
    name = nominal['name']
    options = search.ranked(bud, name)
    if not options:
        raise UnplannedPair('所有候选姿态均未取得无碰撞逆解')
    for _, index, goal, pose in options:
        try:
            pair = plan(goal)
        except UnplannedPair as exc:
            search.records[name]['candidates'][index]['failure'] = str(exc)
            search.log.write('approaches.json', search.records)
            continue
        search.select(name, index, pose)
        return pair
    raise UnplannedPair('可用姿态均未完成往返规划')
