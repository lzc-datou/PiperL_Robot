"""Opt-in launch/measure test in dedicated Domain 91. Owns a mock-only ROS stack."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import ServoStatus
from piper_servo_tracking.srv import SelectVisualTarget, VisionMotion
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Int32MultiArray, String
from std_srvs.srv import Trigger
import yaml

from servo_tracking.core import JOINTS, RobotModel, load_config
from servo_tracking.node import pose_message
from scripts.piperl.simulation_zero import simulated_joints, simulation_joint6_offset
from scripts.task.visual_servo.geometry import DEFAULT, matrix, settings
from tests.visual_servo_kinematics import ROOT, URDF


class Probe(Node):
    def __init__(self, child, *, record_joints=False):
        super().__init__('visual_servo_sim_test')
        self.child = child
        self.status, self.guard = {}, {}
        self.servo_status = None
        self.q = None
        self.joint_history = [] if record_joints else None
        self.mock_history = [] if record_joints else None
        self.owns = False
        ns = '/piper_servo/'
        self.create_subscription(String, ns+'status', self.status_received, 1)
        self.create_subscription(String, ns+'guard/status', self.guard_received, 1)
        self.create_subscription(ServoStatus, ns+'servo_node/status', self.servo_received, 1)
        self.create_subscription(JointState, ns+'commanded_joint_states', self.joints, 32 if record_joints else 1)
        if record_joints:
            self.create_subscription(JointState, ns+'sim/mock_joints', self.mock_joints, 32)
        self.beat = self.create_publisher(Float64, ns+'panel/heartbeat', 1)
        self.board = self.create_publisher(Pose, ns+'sim/board_offset', 1)
        self.visible = self.create_publisher(Bool, ns+'sim/visible', 1)
        self.aruco_ids = self.create_publisher(Int32MultiArray, ns+'sim/aruco_ids', 1)
        self.start = self.create_client(Trigger, ns+'start')
        self.stop = self.create_client(Trigger, ns+'stop')
        self.vision_motion = self.create_client(VisionMotion, ns+'guard/vision_motion')
        self.select_target = self.create_client(SelectVisualTarget, ns+'vision/select_target')
        self.marker_list = None
        self.recording = None
        self.motion_started = None
        self.goal = None
        self.show = True
        self.create_timer(.04, self.fixture)

    def status_received(self, msg):
        self.status = json.loads(msg.data)

    def guard_received(self, msg):
        self.guard = json.loads(msg.data)

    def servo_received(self, msg):
        self.servo_status = {'code': msg.code, 'message': msg.message}

    def joints(self, msg):
        self.q = np.array([msg.position[msg.name.index(n)] for n in JOINTS])
        if self.joint_history is not None:
            stamp = msg.header.stamp
            self.joint_history.append((stamp.sec*10**9+stamp.nanosec, self.q.copy()))

    def mock_joints(self, msg):
        # Private mock topic, upstream of SimActuator. Never replace self.q.
        stamp = msg.header.stamp
        q = [msg.position[msg.name.index(n)] for n in JOINTS]
        self.mock_history.append((stamp.sec*10**9+stamp.nanosec, q))

    def fixture(self):
        if self.owns:
            if not (self.status.get('mode') == self.guard.get('mode') == 'sim'):
                raise RuntimeError('当前模拟执行栈身份发生变化')
            self.beat.publish(Float64(data=time.time()))
            self.visible.publish(Bool(data=self.show))
            if self.marker_list is not None:
                self.aruco_ids.publish(Int32MultiArray(data=self.marker_list))
            if self.recording is not None:
                times, poses, since = self.recording
                idx = np.searchsorted(times, time.monotonic()-since, side='right') - 1
                self.goal = poses[max(0, idx)]
            elif self.motion_started is not None:
                offset = .035 + .012*np.sin(4.*(time.monotonic()-self.motion_started))
                self.set_pose([offset, 0., 0.], 3)
            if self.goal is not None:
                self.board.publish(self.goal)

    def wait(self, condition, seconds, label):
        end = time.monotonic()+seconds
        while time.monotonic() < end and self.child.poll() is None:
            rclpy.spin_once(self, timeout_sec=.03)
            if condition():
                return
        raise RuntimeError(f'{label} 超时或执行栈退出，状态 {self.status} / Guard {self.guard} / Servo {self.servo_status}')

    def set_pose(self, xyz, tilt, roll=0.):
        orientation = Rotation.from_euler('x', tilt, degrees=True)*Rotation.from_euler('z', roll, degrees=True)
        self.goal = pose_message(np.r_[xyz, orientation.as_quat()])

    def check_native_bound(self, model):
        # Inject the same axis-free status as the real J4 incident. This probe
        # owns a mock-only stack in Domain 91, with no hardware inputs or gate.
        assert self.owns and self.status['mode'] == self.guard['mode'] == 'sim'
        origin = model.pose(self.q)[:3]
        self.set_pose([.035, 0., 0.], 3, 30)
        self.wait(lambda: np.linalg.norm(model.pose(self.q)[:3]-origin) > .004 and
                  self.status.get('position_error_mm', 0.) > 12, 5, '边界注入前正在追踪')
        pub = self.create_publisher(ServoStatus, '/piper_servo/servo_node/status', 1)
        try:
            self.wait(lambda: pub.get_subscription_count() > 0, 2, '测试状态匹配 Guard')
            timer = self.create_timer(.02, lambda: pub.publish(ServoStatus(code=6, message='joint bound')))
            try:
                self.wait(lambda: self.guard.get('pause_cause') == 'joint_bound', 2, '原生关节边界暂停')
            finally:
                self.destroy_timer(timer)
        finally:
            self.destroy_publisher(pub)
        self.wait(lambda: self.guard.get('stop_confirmed') and self.status.get('boundary', '').startswith('Servo'),
                  4, '边界停稳且会话保留')
        generation, held = self.guard['stop_generation'], self.q.copy()
        self.wait(self.vision_motion.service_is_ready, 2., 'Guard 视觉保持服务已连接')
        # The older generation is what an in-flight vision hold sent before
        # receiving the native Servo stop would carry.
        reply = self.vision_motion.call_async(VisionMotion.Request(enable=False, stop_generation=generation-1))
        self.wait(reply.done, 2., '并发缺板保持得到确认')
        assert reply.result().success and self.guard['stop_generation'] == generation
        self.set_pose([.045, 0., 0.], 3, 30)
        until = time.monotonic()+.6
        self.wait(lambda: time.monotonic() >= until, 2, '继续向外时保持')
        assert self.status['active'] and self.guard['gate_closed'] and np.max(abs(self.q-held)) < .003
        self.set_pose([-.018, 0., 0.], 3, 30)
        self.wait(lambda: self.status['active'] and not self.status.get('boundary') and
                  self.guard['state'] == 'running' and np.max(abs(self.q-held)) > .005,
                  8, '反向移板恢复实际运动')
        assert self.guard['stop_generation'] == generation

    def call(self, client, request):
        self.wait(client.service_is_ready, 3, '测试服务存在')
        future = client.call_async(request)
        self.wait(future.done, 3, '测试服务应答')
        return future.result()

    def check_aruco(self, results):
        self.show = True
        self.set_pose([.015, 0., 0.], 3)
        self.marker_list = [200]
        self.wait(lambda: self.status.get('visual_target_selectable'), 5, '允许选择目标')
        result = self.call(self.select_target, SelectVisualTarget.Request(target_type='aruco', marker_id=100))
        assert result.success, result.message
        self.wait(lambda: self.status.get('visual_detected_ids') == [200], 8, '相机识别到干扰码')
        q0 = self.q.copy()
        assert self.call(self.start, Trigger.Request()).success
        deadline = time.monotonic()+.6
        self.wait(lambda: time.monotonic() > deadline and self.status['active'], 2, '等待指定板号')
        assert self.status['visual_locked_id'] is None and self.guard['gate_closed']
        assert np.max(abs(self.q-q0)) < .003
        results.append('explicit_id_waits_in_place')
        self.marker_list = [100, 200]
        self.wait(lambda: self.status.get('visual_locked_id') == 100 and self.guard.get('state') == 'running'
                  and np.max(abs(self.q-q0)) > .005, 8, '锁定指定码并有实际关节运动')
        result = self.call(self.select_target, SelectVisualTarget.Request(target_type='chessboard', marker_id=-1))
        assert not result.success
        results.append('reject_switch_while_active')
        self.set_pose([.040, 0., 0.], 3)
        self.wait(lambda: (self.status.get('position_error_mm') or 0.) > 15., 5, '移码后产生待跟踪误差')
        self.marker_list = [200]
        self.wait(lambda: self.status.get('frozen_target') and self.status['visual_detected_ids'] == [200],
                  4, '目标出画时冻结最后目标且仍看到干扰码')
        q_lost = self.q.copy()
        self.wait(lambda: self.guard.get('stop_confirmed') and self.guard.get('gate_closed')
                  and self.status.get('waiting_for_target'), 12, '丢码续行并停稳')
        assert self.status['active'] and self.status['visual_locked_id'] == 100
        assert np.max(abs(self.q-q_lost)) > .003
        results.append('lost_id_finishes_without_handoff')
        self.set_pose([.010, -.006, 0.], 3)
        self.marker_list = [100, 200]
        self.wait(lambda: self.guard['state'] == 'running' and not self.status.get('waiting_for_target'),
                  10, '同一码重现并恢复')
        self.marker_list = [100, 100, 200]
        self.wait(lambda: self.guard.get('stop_confirmed') and self.guard.get('gate_closed')
                  and '重复' in self.status.get('input_detail', ''), 8, '重复 ID 时停稳')
        assert self.status['active'] and self.status['visual_locked_id'] == 100
        results.append('same_id_recovers_duplicate_holds')
        assert self.call(self.stop, Trigger.Request()).success
        self.wait(lambda: self.status.get('visual_target_selectable'), 5, '停止后允许改选自动锁定')
        assert self.call(self.select_target, SelectVisualTarget.Request(target_type='aruco', marker_id=-1)).success
        self.marker_list = [73]
        self.set_pose([-.018, .012, 0.], 3)
        q_new = self.q.copy()
        assert self.call(self.start, Trigger.Request()).success
        self.wait(lambda: self.status.get('visual_locked_id') == 73 and self.guard['state'] == 'running'
                  and np.max(abs(self.q-q_new)) > .005, 8, '自动跟随新 ID')
        results.append('automatic_unlisted_id')
        assert self.call(self.stop, Trigger.Request()).success
        self.wait(lambda: self.status.get('visual_target_selectable'), 5, '停稳后允许切回棋盘格')
        assert self.call(self.select_target, SelectVisualTarget.Request(target_type='chessboard', marker_id=-1)).success
        self.wait(lambda: self.status.get('visual_target_type') == 'chessboard' and
                  self.status.get('angle_deg') is not None, 8, '恢复棋盘格图像识别')
        assert not self.status['active'] and self.guard['gate_closed']
        q_board = self.q.copy()
        self.set_pose([.018, 0., 0.], 3)
        assert self.call(self.start, Trigger.Request()).success
        self.wait(lambda: self.guard['state'] == 'running' and np.max(abs(self.q-q_board)) > .005,
                  8, '重新开启并跟随棋盘格')
        assert self.call(self.stop, Trigger.Request()).success
        self.wait(lambda: self.status.get('visual_target_selectable'), 5, '最终停稳')
        results.append('switch_back_and_track_chessboard')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim-input', choices=('pose', 'image'), default='pose')
    parser.add_argument('--aruco', action='store_true', help='验收 ArUco 与棋盘格在同一会话切换')
    parser.add_argument('--replay-start', type=Path, help='实机 tracking.jsonl，用模拟关节重放起步时的板中心与法线')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '91':
        parser.error('此自动验收专用 PIPERL_ROS_DOMAIN_ID=91')
    cfg = settings()
    model = RobotModel(URDF.read_text(), tip='link6')
    home = matrix(model.pose(load_config(cfg['servo_config'])['initial_joints']))
    # A test workspace face only 4 cm away lets the board stay in frame even
    # during boundary entry. All other limits remain the production limits.
    data = yaml.safe_load(DEFAULT.read_text())
    # These tracking regressions place the board relative to the fixture's initial TCP.
    data.update(servo_config=cfg['servo_config'], board_config=cfg['board_config'])
    if not args.aruco:
        data.update(workspace_min_m=[-.7, -.7, -.2], workspace_max_m=[float(home[0, 3]+.04), .7, .85])
    directory = ROOT/'outputs/tasks/visual_servo'/f'ros_test_{time.time_ns()}'
    directory.mkdir(parents=True)
    test_board = yaml.safe_load(Path(cfg['board_config']).read_text())
    test_board['target'] = 'aruco' if args.aruco else 'chessboard'
    board_path = directory/'board_config.yaml'
    board_path.write_text(yaml.safe_dump(test_board))
    data['board_config'] = str(board_path)
    recording = None
    if args.replay_start:
        with args.replay_start.open() as log:
            rows = [json.loads(line) for line in log]
        start = next(row for row in rows if 'planning_start_rad' in row)
        servo = yaml.safe_load(Path(cfg['servo_config']).read_text())
        servo['control_config'] = load_config(cfg['servo_config'])['control_config']
        servo['initial_joints'] = start['planning_start_rad']
        servo['simulation_joint_coordinates'] = 'nominal'
        home = matrix(model.pose(servo['initial_joints']))
        servo_path = directory/'servo.yaml'
        servo_path.write_text(yaml.safe_dump(servo))
        data.update(servo_config=str(servo_path), workspace_min_m=cfg['workspace_min_m'],
                    workspace_max_m=cfg['workspace_max_m'])
        times, poses = [], []
        for row in rows:
            if 'raw_center_m' not in row or not row.get('raw_normal'):
                continue
            t = row['source_stamp'] - start['source_stamp']
            if t < 0 or t > 12 or (times and t <= times[-1]):
                continue
            center = home[:3, :3].T @ (row['raw_center_m'] - home[:3, 3])
            normal = home[:3, :3].T @ row['raw_normal']
            rotation, _ = Rotation.align_vectors([normal], [[0., 0., 1.]])
            poses.append(pose_message(np.r_[center - [0., 0., cfg['distance_m']], rotation.as_quat()]))
            times.append(t)
        assert len(times) >= 2
        recording = (times, poses)
    path = directory/'config.yaml'
    path.write_text(yaml.safe_dump(data))
    rclpy.init(args=[])
    graph = rclpy.create_node('visual_test_discovery')
    deadline = time.monotonic()+1.5
    while time.monotonic() < deadline:
        rclpy.spin_once(graph, timeout_sec=.1)
        if any(ns == '/piper_servo' for _, ns in graph.get_node_names_and_namespaces()):
            raise RuntimeError('专用 domain 已有运行栈')
    graph.destroy_node()
    with (directory/'launcher.log').open('w') as log:
        child = subprocess.Popen([sys.executable, 'scripts/task/visual_servo/run.py', '--mode', 'sim',
            '--config', str(path), '--no-rviz', '--sim-input', args.sim_input], cwd=ROOT,
            stdout=log, stderr=subprocess.STDOUT)
        p = Probe(child)
        results, measurements = [], {}
        try:
            p.wait(lambda: p.status.get('mode') == p.guard.get('mode') == 'sim' and
                   'visual_branch' in p.status and p.q is not None, 45, '模拟反馈与后端连接')
            p.show = recording is not None
            p.owns = True
            p.set_pose([0., 0., 0.], 3)
            if args.aruco:
                p.wait(lambda: p.status.get('servo_ready') and p.start.service_is_ready() and
                       p.count_subscribers('/piper_servo/arm_controller/joint_trajectory') == 1, 12, 'Servo 就绪')
                p.check_aruco(results)
                print('通过', ', '.join(results))
                return
            if recording:
                p.recording = (*recording, time.monotonic())
            p.wait(lambda: p.status.get('source_ok') and p.status.get('servo_ready')
                   and p.status.get('view_geometry_available')
                   and p.count_subscribers('/piper_servo/arm_controller/joint_trajectory') == 1
                   and p.count_publishers('/piper_servo/guard/trajectory_tail') == 1
                   and p.start.service_is_ready()
                   and (p.status.get('last_missing_exposure') if recording is None else p.status.get('angle_deg') is not None), 12, '相机与控制器就绪')
            p.motion_started = time.monotonic()
            q_start = p.q.copy()
            until = time.monotonic()+.5
            p.wait(lambda: time.monotonic() >= until, 1., '面板心跳')
            future = p.start.call_async(Trigger.Request())
            p.wait(future.done, 3, '开启跟踪')
            assert future.result().success, future.result().message
            if not recording:
                until = time.monotonic()+1.8
                p.wait(lambda: time.monotonic() >= until and p.status.get('waiting_for_target'), 3, '空画面等待')
                assert p.status['active'] and p.guard['gate_closed'] and np.max(abs(p.q-q_start)) < .003
                results.append('start_without_board')
                p.show = True
            p.wait(lambda: p.guard.get('state') == 'running', 6, 'Guard 开门')
            generation = p.guard['stop_generation']
            if recording:
                expected = simulated_joints(servo['initial_joints'], simulation_joint6_offset('piper_l'))
                assert np.max(abs(q_start - expected)) < .003
                p.wait(lambda: np.linalg.norm(model.pose(p.q)[:3]-home[:3, 3]) > .02, 8, '实测起点出发')
                p.wait(lambda: time.monotonic() >= p.recording[2] + 12. and
                       p.status.get('position_error_mm', 999.) < 5 and p.status['active'] and
                       p.guard['state'] == 'running', 45, '反馈 TCP 收敛到重放目标')
                assert p.guard['stop_generation'] == generation
                results.append('recorded_start_converged')
                print('通过', args.replay_start, '位置误差 mm', p.status['position_error_mm'])
                return
            p.wait(lambda: np.linalg.norm(model.pose(p.q)[:3]-model.pose(q_start)[:3]) > .012,
                   6, '棋盘持续移动时从远处起步')
            assert p.guard['stop_generation'] == generation
            results.append('moving_target_start')
            p.motion_started = None
            p.set_pose([0., 0., 0.], 3)
            p.wait(lambda: np.linalg.norm(model.pose(p.q)[:3]-home[:3, 3]) < .002, 8, '跟随棋盘回到起点')
            q0 = p.q.copy()
            p.set_pose([0., 0., 0.], 3, 30)
            deadline = time.monotonic()+1.5
            p.wait(lambda: time.monotonic() >= deadline, 2, '纯滚转观察')
            assert p.status['active'] and np.max(abs(p.q-q0)) < .012
            results.append('pure_roll')
            p.check_native_bound(model)
            results.append('native_joint_bound_stop_and_reverse')
            p.set_pose([0., .018, 0.], 8)
            p.wait(lambda: p.status.get('visual_branch') == '位置跟踪 · 姿态纠偏', 3, '带外纠偏')
            p.wait(lambda: (p.status.get('angle_deg') or 180) <= 5 and p.status['active'] and
                   np.linalg.norm(model.pose(p.q)[:3]-model.pose(q0)[:3]) > .007, 10, '反馈 FK 纠偏与平移')
            results.append('tilt_and_translation')
            wall = data['workspace_max_m'][0]
            start_x = model.pose(p.q)[0]
            generation = p.guard['stop_generation']
            p.set_pose(home[:3, :3].T @ [.065, 0., 0.], 3)
            p.wait(lambda: p.status.get('nearby_motion') and p.status['active'] and
                   p.guard['state'] == 'running' and model.pose(p.q)[0]-start_x > .008,
                   6, '目标在工作空间外，机械臂仍先朝目标推进')
            assert p.guard['stop_generation'] == generation and not p.status.get('boundary')
            p.wait(lambda: bool(p.status.get('boundary')) and p.guard.get('stop_confirmed') and
                   p.guard.get('gate_closed'), 8, '到达工作空间边界后保持与停稳')
            final_x = model.pose(p.q)[0]
            assert generation+1 == p.guard['stop_generation']
            assert p.status['boundary'] == '工作空间 X上限' and -.001 <= wall-final_x < .004
            measurements.update(workspace_advance_mm=(final_x-start_x)*1000.,
                                workspace_remaining_mm=(wall-final_x)*1000.)
            held = p.q.copy()
            generation = p.guard['stop_generation']
            deadline = time.monotonic()+.5
            p.wait(lambda: time.monotonic() >= deadline, 1, '边界保持观测')
            assert np.max(abs(p.q-held)) <= .003
            p.set_pose([0., -.02, 0.], 8)
            p.wait(lambda: p.status['active'] and not p.status['boundary'] and
                   p.guard['state'] == 'running' and np.max(abs(p.q-held)) > .008, 10, '退回同会话恢复')
            assert p.guard['stop_generation'] == generation
            results.append('boundary_stop_and_retreat')
            p.wait(lambda: model.pose(p.q)[0] < wall-.02, 4, '恢复测试起点留有工作空间余量')
            p.show = False
            p.wait(lambda: p.guard.get('stop_confirmed') and p.status.get('waiting_for_target'),
                   10, '缺板后等待棋盘重现')
            start_x = model.pose(p.q)[0]
            generation = p.guard['stop_generation']
            p.set_pose(home[:3, :3].T @ [.065, 0., 0.], 3)
            p.show = True
            p.wait(lambda: p.status['active'] and p.status.get('nearby_motion') and
                   p.guard['state'] == 'running' and model.pose(p.q)[0]-start_x > .008,
                   8, '重见超出工作空间的棋盘后分段接近')
            assert p.guard['stop_generation'] == generation
            measurements['reacquired_approach_mm'] = (model.pose(p.q)[0]-start_x)*1000.
            results.append('reacquire_outside_workspace')
            p.set_pose([0., -.02, 0.], 8)
            p.wait(lambda: model.pose(p.q)[0] < wall-.02 and p.guard['state'] == 'running',
                   8, '回到工作空间内继续测试')
            # Move A while visible, hide during transit, compare FK to the
            # unchanged last vision revision rather than to an assumed ideal board pose.
            p.set_pose([.045, -.012, 0.], 12)
            p.wait(lambda: p.status.get('position_error_mm', 0) > 30 and
                   (p.status.get('orientation_error_deg') or 0) > 2, 5, '遮挡前尚有位置及姿态误差')
            p.show = False
            p.wait(lambda: p.status.get('frozen_target'), 3, '已锁存最后目标')
            revision = p.status['frozen_revision']
            start_error = p.status['position_error_mm']
            measurements.update(occluded_start_mm=start_error, occluded_start_deg=p.status['orientation_error_deg'])
            q_lost = p.q.copy()
            p.wait(lambda: p.status.get('waiting_for_target') and p.status['active']
                   and p.guard.get('stop_confirmed') and p.guard.get('gate_closed'), 12, '遮挡中完成最后目标')
            assert revision == p.status['target_revision'] and start_error > 8
            assert p.status['position_error_mm'] < 3 and p.status['orientation_error_deg'] < 1.15
            assert np.max(abs(p.q-q_lost)) > .005 and '已到达' in p.status['state']
            measurements.update(arrived_mm=p.status['position_error_mm'], arrived_deg=p.status['orientation_error_deg'])
            held = p.q.copy()
            until = time.monotonic()+.7
            p.wait(lambda: time.monotonic() >= until, 2, '到位停稳')
            assert np.max(abs(p.q-held)) <= .003 and p.guard['gate_closed']
            results.append('occluded_target_reached_and_held')
            # Leave enough travel after the first feedback movement to hide
            # the board again while the recovered target is still in flight.
            p.set_pose([-.012, -.012, 0.], 12)
            p.show = True
            p.wait(lambda: p.status['active'] and p.guard['state'] == 'running'
                   and home[:3, 0] @ (model.pose(held)[:3]-model.pose(p.q)[:3]) > .007
                   and not p.status.get('waiting_for_target'),
                   8, '重获棋盘自动续跟')
            results.append('reacquire_after_arrival')
            p.show = False
            p.wait(lambda: p.status.get('frozen_target') and p.status['position_error_mm'] > 10,
                   4, '第二次遮挡且仍在前往最后目标')
            frozen = p.status['frozen_revision']
            generation = p.guard['stop_generation']
            at_turn = model.pose(p.q)[:3].copy()
            p.set_pose([.050, -.012, 0.], 12)
            p.show = True
            p.wait(lambda: p.status['active'] and p.guard['state'] == 'running'
                   and not p.status['frozen_target'] and p.status['target_revision'] > frozen
                   and home[:3, 0] @ (model.pose(p.q)[:3]-at_turn) > .007,
                   8, '到达前重获棋盘并反向运动')
            assert p.guard['stop_generation'] == generation
            results.append('reacquire_during_frozen_motion')
            p.show = False
            p.wait(lambda: p.status.get('frozen_target'), 4, '再次遮挡')
            future = p.stop.call_async(Trigger.Request())
            p.wait(lambda: future.done() and not p.status['active'] and p.guard.get('state') == 'idle',
                   4, '手动停止撤销最后目标')
            assert future.result().success and p.guard['gate_closed']
            future = p.start.call_async(Trigger.Request())
            p.wait(lambda: future.done() and p.status['active'] and p.status['waiting_for_target'],
                   4, '重新开启时空画面等待')
            assert future.result().success and p.guard['gate_closed'] and not p.status['frozen_target']
            future = p.stop.call_async(Trigger.Request())
            p.wait(lambda: future.done() and not p.status['active'], 3, '空画面等待时可停止')
            p.show = True
            until = time.monotonic()+.6
            p.wait(lambda: time.monotonic() >= until and p.status.get('angle_deg') is not None,
                   4, '停止后再次看到棋盘只预览')
            assert p.guard['gate_closed'] and not p.status['active']
            results.append('stop_and_restart_without_stale_target')
            print('通过', ', '.join(results))
        finally:
            (directory/'results.json').write_text(json.dumps(dict(passed=results, measurements=measurements, status=p.status,
                guard=p.guard, servo_status=p.servo_status), ensure_ascii=False, indent=2))
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=10)
            p.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
