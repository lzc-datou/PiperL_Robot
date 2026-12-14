"""Repeatable simulation through the RViz marker feedback and normal IK approval."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import InteractiveMarkerFeedback as Marker
import yaml

from scripts.task.servo_tracking.cartesian_control import load_control_config
from scripts.task.servo_tracking.core import JOINTS, RobotModel
from scripts.task.servo_tracking.node import pose_message
from scripts.task.servo_tracking.trial_trajectory import PROFILES, offset
from scripts.task.visual_servo.trial_report import interpolate, response
ROOT = Path(__file__).resolve().parents[1]


class Probe(Node):
    def __init__(self, child):
        super().__init__('rviz_position_trial')
        self.child = child
        self.status, self.guard = {}, {}
        self.servo_status = None
        self.owns = False
        ns = '/piper_servo/'
        self.create_subscription(String, ns+'status', lambda m: self.status.update(json.loads(m.data)), 1)
        self.create_subscription(String, ns+'guard/status', lambda m: self.guard.update(json.loads(m.data)), 1)
        self.create_subscription(ServoStatus, ns+'servo_node/status', self.on_servo, 1)
        self.heartbeat = self.create_publisher(Float64, ns+'panel/heartbeat', 1)
        self.create_timer(.04, self.panel_tick)
        self.start = self.create_client(Trigger, ns+'start')

    def on_servo(self, msg):
        self.servo_status = msg.code

    def panel_tick(self):
        if self.owns:
            if self.status.get('mode') != 'sim' or self.guard.get('mode') != 'sim':
                raise RuntimeError('仿真身份发生变化')
            self.heartbeat.publish(Float64(data=time.time()))

    def wait_marker_ready(self):
        # A new InteractiveMarkerServer owns a one-second client exclusion
        # window. Wait for the first aligned target before timing that window.
        self.wait(lambda: self.status.get('target_revision', 0) > 0 and self.servo_status is not None
                  and self.status.get('feedback_accepted'), 12, '目标球和 Servo 初始化')
        ready = time.monotonic()
        self.wait(lambda: time.monotonic()-ready > 1., 3, '交互客户端就绪')

    def wait(self, condition, seconds, label):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline and self.child.poll() is None:
            rclpy.spin_once(self, timeout_sec=.01)
            if condition():
                return
        raise RuntimeError(f'{label} 超时或执行栈退出，状态 {self.status} / {self.guard}')


def run(directory, algorithm, profile, motion="translation", candidate=None, speed_scale=.5, drag_scale=1., tcp_file=None,
        effector_type=None):
    directory.mkdir(parents=True)
    config = load_control_config()
    config['algorithm'] = algorithm
    if algorithm == 'candidate':
        config = load_control_config(candidate)
    elif algorithm in ('velocity', 'predictive', 'normal'):
        config = load_control_config(ROOT/'scripts/task/servo_tracking/config/control_velocity.yaml')
    elif algorithm == 'bs':
        config.update(algorithm='pi', attitude_backstepping=True)
    path = directory/'control.yaml'
    path.write_text(yaml.safe_dump(config))
    sessions = ROOT/'outputs/servo_tracking'
    domain = os.environ['ROS_DOMAIN_ID']
    existing = set(sessions.glob(f'*_sim_d{domain}_*'))
    launch = [sys.executable, 'scripts/task/servo_tracking/run.py', '--mode', 'sim', '--no-rviz']
    if algorithm in ('velocity', 'predictive', 'normal'):
        launch.append('--velocity-servo')
        if algorithm != 'velocity':
            launch.append('--predictive')
        if algorithm == 'normal':
            launch.extend(['--task-space', 'position-normal', '--nullspace'])
    else:
        launch.extend(['--control-config', str(path)])
    if effector_type or tcp_file:
        launch.extend(['--effector-type', effector_type or 'd405_connector'])
    if tcp_file:
        launch.extend(['--tcp-file', str(tcp_file.resolve())])
    child = subprocess.Popen(launch, cwd=ROOT)
    p = Probe(child)
    samples, events, jogs, states, twists = [], [], [], [], []
    joint_references, velocity_packets = [], []
    measured_quats, target_quats = [], []
    latest_q = []
    try:
        p.wait(lambda: p.status.get('mode') == p.guard.get('mode') == 'sim'
               and p.status.get('control_algorithm') == config['algorithm']
               and p.status.get('attitude_backstepping') == config['attitude_backstepping']
               and set(sessions.glob(f'*_sim_d{domain}_{child.pid}')) - existing, 50, 'RViz 跟踪栈')
        p.owns = True
        params = p.create_client(GetParameters, '/piper_servo/move_group/get_parameters')
        p.wait(params.service_is_ready, 5, '机器人模型')
        future = params.call_async(GetParameters.Request(names=['robot_description']))
        p.wait(future.done, 5, '读取模型')
        effective = next(iter(set(sessions.glob(f'*_sim_d{domain}_{child.pid}')) - existing))/'control.yaml'
        if effective.exists():
            path.write_bytes(effective.read_bytes())
        model = RobotModel(future.result().values[0].string_value)
        marker = p.create_publisher(Marker, '/piper_servo/target/feedback', 10)

        def stamp(msg):
            return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9

        def joints(msg):
            q = [msg.position[msg.name.index(n)] for n in JOINTS]
            latest_q[:] = q
            pose = model.pose(q)
            samples.append([stamp(msg), *pose[:3]])
            measured_quats.append(pose[3:].tolist())

        from control_msgs.msg import JointTrajectoryControllerState
        def reference(msg):
            if list(msg.joint_names) == JOINTS and len(msg.reference.velocities) == 6:
                joint_references.append([stamp(msg), *msg.reference.velocities])
        p.create_subscription(JointTrajectoryControllerState, '/piper_servo/arm_controller/controller_state',
                              reference, 100)

        p.create_subscription(JointState, '/piper_servo/control/mit_reference',
                              lambda msg: velocity_packets.append([stamp(msg), *msg.velocity]), 100)

        def twist(msg):
            v = msg.twist.linear
            twists.append([stamp(msg), v.x, v.y, v.z])

        p.create_subscription(TwistStamped, '/piper_servo/servo_node/delta_twist_cmds', twist, 20)
        p.create_subscription(JointState, '/piper_servo/commanded_joint_states', joints, 20)
        p.create_subscription(JointJog, '/piper_servo/servo_node/delta_joint_cmds',
                              lambda m: jogs.append([stamp(m), *m.velocities]), 20)
        p.wait(lambda: samples and p.status.get('feedback_accepted') and p.servo_status is not None and p.start.service_is_ready()
               and marker.get_subscription_count(), 15, '目标入口')
        p.wait(lambda: p.count_subscribers('/piper_servo/arm_controller/joint_trajectory') == 1,
               12, '关节轨迹控制器订阅')
        p.wait_marker_ready()
        speed_pub = p.create_publisher(Float64, '/piper_servo/speed_scale', 1)
        p.wait(lambda: speed_pub.get_subscription_count() > 0, 3, '倍率订阅')
        speed_pub.publish(Float64(data=speed_scale))
        p.wait(lambda: p.status.get('speed_scale') == speed_scale, 3, '倍率生效')
        future = p.start.call_async(Trigger.Request())
        p.wait(future.done, 5, '开启跟踪')
        if not future.result().success:
            raise RuntimeError(future.result().message)
        p.wait(lambda: p.status.get('active') and p.guard.get('state') == 'running', 10, 'Guard')
        origin = model.pose(latest_q)
        goal = origin.copy()

        def event(kind):
            msg = Marker()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = p.get_clock().now().to_msg()
            msg.client_id, msg.marker_name, msg.control_name = 'position_trial', 'tcp_target', 'move_y'
            msg.event_type, msg.pose = kind, pose_message(goal)
            marker.publish(msg)
            target_quats.append(goal[3:].tolist())
            events.append([stamp(msg), kind, *goal[:3]])
            states.append([stamp(msg), p.guard.get('state'), p.guard.get('pause_cause'),
                           p.status.get('reachability'), p.status.get('target_revision'),
                           p.status.get('execution_feedback'), p.status.get('approved_revision'),
                           p.status.get('approved_tcp_m'), p.servo_status, p.status.get('task_priority'), p.status.get('motion_diagnostics')])

        event(Marker.MOUSE_DOWN)
        start = events[-1][0]
        frequency = PROFILES[profile][1]
        duration = (6.22 if motion == 'drag' else 6)/frequency
        # Reproducible irregular reversals, without passing the motion law to the controller.
        rng = np.random.default_rng(20261212)
        moves = [(rng.uniform(.020, .045), rng.uniform(.32, .44), rng.uniform(.32, .44))
                 for _ in range(6)]
        axis = np.ones(3)/np.sqrt(3)
        start_rotation = Rotation.from_quat(origin[3:])
        for i in range(1, round(duration*30)+1):
            p.wait(lambda: p.get_clock().now().nanoseconds*1e-9 >= start+i/30, 1, '轨迹时钟')
            elapsed = p.get_clock().now().nanoseconds*1e-9-start
            if motion != 'rotation':
                goal[1] = origin[1]+offset(profile, elapsed)
            if motion != 'translation':
                angle = np.deg2rad(6)*np.sin(2*np.pi*frequency*elapsed)
                goal[3:] = (Rotation.from_rotvec(axis*angle)*start_rotation).as_quat()
            if motion in ('cruise', 'smooth_stop'):
                # Half-period forward ramp, pause, reverse ramp, pause.
                phase = elapsed*frequency % 1.
                goal[1] = origin[1]+.070*drag_scale*np.interp(phase, [0., .35, .5, .85, 1.], [0., 1., 1., 0., 0.])
                if motion == 'smooth_stop':
                    # Integrate a raised-cosine speed ramp; only poses reach the controller.
                    t = min(phase % .5, .35)
                    ramp = .10
                    def ramp_distance(u):
                        return .5*(u-ramp/np.pi*np.sin(np.pi*u/ramp))
                    if t < ramp:
                        travel = ramp_distance(t)
                    elif t <= .35-ramp:
                        travel = t-.5*ramp
                    else:
                        travel = .35-ramp-ramp_distance(.35-t)
                    fraction = travel/(.35-ramp)
                    goal[1] = origin[1]+.070*drag_scale*(fraction if phase < .5 else 1.-fraction)
                goal[3:] = origin[3:]
            if motion == 'variable':
                cycle, phase = divmod(min(elapsed*frequency, 6.), 1.)
                amplitude, rise, fall = moves[min(5, int(cycle))]
                u = np.clip(phase/rise if phase < .5 else 1.-(phase-.5)/fall, 0., 1.)
                goal[1] = origin[1]+drag_scale*amplitude*u**3*(10.-15.*u+6.*u**2)
                goal[3:] = origin[3:]
            if motion == 'step':
                sign = 1 if (elapsed*frequency) % 1 < .5 else -1
                goal[1] = origin[1]+sign*.03*drag_scale
                goal[3:] = (Rotation.from_rotvec(axis*sign*np.deg2rad(6))*start_rotation).as_quat()
            if motion == 'drag':
                # Asymmetric hand-like path with stops and abrupt reversals, held out of tuning.
                phase = (elapsed*frequency) % 1
                knots = [0., .20, .35, .60, .78, 1.]
                displacement = np.array([np.interp(phase, knots, values) for values in
                                         ([0, 8, 8, -5, -5, 0], [0, 19, 19, -14, -14, 0],
                                          [0, -4, -4, 8, 8, 0])])
                goal[:3] = origin[:3]+.001*drag_scale*displacement
                angle = np.deg2rad(np.interp(phase, knots, [0,4,4,-6,-6,0]))
                goal[3:] = (Rotation.from_rotvec(axis*angle)*start_rotation).as_quat()
            event(Marker.POSE_UPDATE)
            if not p.status.get('active'):
                raise RuntimeError(str(p.status))
        if motion != 'drag':
            goal[:] = origin
        event(Marker.MOUSE_UP)
        released = events[-1][0]
        p.wait(lambda: samples[-1][0] >= released+13., 16, '松手与静止保持反馈')
        t, xyz = np.asarray(samples)[:, 0], np.asarray(samples)[:, 1:]
        cycles = []
        sent = np.asarray(events)
        for i in range(1, 6):
            grid = start+(i+np.arange(100)/100)/frequency
            measured = interpolate(t, xyz, grid, .05)
            reference = interpolate(sent[:, 0], sent[:, 2:], grid, .08)
            if measured is None or reference is None:
                raise RuntimeError(f'cycle {i}: discontinuous input/feedback')
            fit = response(grid, reference[:, 1], measured[:, 1], frequency, .001)
            if motion == 'rotation':
                fit = {}
            if fit is None:
                raise RuntimeError(f'cycle {i}: insufficient motion')
            # Check every FK sample as well as the phase grid. A small
            # excursion at the turn alone cannot establish accurate tracking.
            sample_phase = (t-start)*frequency-i
            in_cycle = (sample_phase >= 0.) & (sample_phase < 1.)
            desired = np.column_stack([np.interp(t[in_cycle], sent[:, 0], col)
                                       for col in sent[:, 2:].T])
            fit['tracking_peak_mm'] = 1000*np.linalg.norm(xyz[in_cycle]-desired, axis=1).max()
            if motion not in ('translation','cruise','smooth_stop','variable'):
                rt = Slerp(sent[:,0], Rotation.from_quat(target_quats))(grid)
                ra = Slerp(t, Rotation.from_quat(measured_quats))(grid)
                desired_angle = (rt*start_rotation.inv()).as_rotvec() @ axis
                measured_angle = (ra*start_rotation.inv()).as_rotvec() @ axis
                angular = response(grid, desired_angle, measured_angle, frequency, .001)
                if angular is None:
                    raise RuntimeError('insufficient orientation response')
                fit.update(angular_lag_ms=angular['lag_ms'], angular_ratio=angular['amplitude_ratio'],
                           angle_p95_deg=np.percentile(np.rad2deg((rt.inv()*ra).magnitude()), 95),
                           angular_overshoot_deg=np.rad2deg(max(0., measured_angle.max()-desired_angle.max(),
                                                               desired_angle.min()-measured_angle.min())))
            if motion in ('cruise', 'smooth_stop'):
                phase = np.arange(100)/100
                steady = ((phase >= .17) & (phase < .33)) | ((phase >= .67) & (phase < .83))
                if motion == 'smooth_stop':
                    steady = ((phase >= .17) & (phase < .25)) | ((phase >= .67) & (phase < .75))
                fit['cruise_p95_mm'] = 1000*np.percentile(np.linalg.norm(measured[steady]-reference[steady], axis=1), 95)
                end = .25 if motion == 'smooth_stop' else .33
                native_steady = (((sample_phase >= .17) & (sample_phase < end)) |
                                 ((sample_phase >= .67) & (sample_phase < end+.5)))
                sent_xyz = np.column_stack([np.interp(t[native_steady], sent[:, 0], col)
                                            for col in sent[:, 2:].T])
                fit['cruise_peak_mm'] = 1000*np.linalg.norm(xyz[native_steady]-sent_xyz, axis=1).max()
                # Include crossings during the braking ramp as well as the dwell.
                approach = .25 if motion == 'smooth_stop' else .35
                top = (sample_phase >= approach) & (sample_phase < .5)
                bottom = (sample_phase >= approach+.5) & (sample_phase < 1.)
                fit['stop_overshoot_mm'] = 1000*max(0., xyz[top, 1].max()-origin[1]-.070*drag_scale,
                                                     origin[1]-xyz[bottom, 1].min())
            if motion in ('combined', 'translation', 'drag'):
                if motion == 'drag':
                    turns = ((.20, .0, .5), (.60, .35, 1.))
                else:
                    turns = ((.25, .0, .5), (.75, .5, 1.))
                excursions = []
                for at, left, right in turns:
                    # Use the actual marker endpoint nearest this extremum,
                    # and measure FK travel along the incoming target tangent.
                    near = abs((sent[:, 0]-start)*frequency-i-at) <= .05
                    previous = interpolate(sent[:, 0], sent[:, 2:], [start+(i+at-.08)/frequency], .08)[0]
                    points = sent[near, 2:]
                    end = points[np.argmax(np.linalg.norm(points-previous, axis=1))]
                    direction = end-previous
                    direction /= np.linalg.norm(direction)
                    region = (sample_phase >= left) & (sample_phase < right)
                    excursions.append(max(0., ((xyz[region]-end) @ direction).max()))
                fit['turn_peak_mm'] = 1000*max(excursions)
            cycles.append(dict(**fit, p95_mm=1000*np.percentile(np.linalg.norm(measured-reference, axis=1), 95),
                               overshoot_mm=1000*max(0., measured[:,1].max()-reference[:,1].max(),
                                                    reference[:,1].min()-measured[:,1].min())))
        held = interpolate(t, xyz, released+np.linspace(3., 13., 1001), .05)
        if held is None:
            raise RuntimeError('静止测量期间反馈不连续')
        if not p.status.get('active') or p.guard.get('state') not in ('running', 'holding'):
            raise RuntimeError(f'松手后会话中断: {p.status} / {p.guard}')
        result = dict(speed_scale=speed_scale, drag_scale=drag_scale, motion=motion, algorithm=algorithm, profile=profile, cycles=cycles, origin=origin.tolist(),
                      release_error_mm=1000*np.linalg.norm(held[0]-goal[:3]),
                      hold_jitter_p95_mm=1000*np.percentile(np.linalg.norm(held-held.mean(axis=0), axis=1), 95),
                      final_guard_state=p.guard.get('state'),
                      guard_states=sorted({s[1] for s in states}), start=start,
                      peak_jog_rad_s=float(np.max(np.abs(np.asarray(jogs)[:,1:]))))
        # Express the millimetre requirement using worst samples, not percentiles.
        if 'cruise_peak_mm' in cycles[0]:
            cruise_peak = max(c['cruise_peak_mm'] for c in cycles)
            stop_peak = max(c['stop_overshoot_mm'] for c in cycles)
            result['acceptance_1mm'] = dict(cruise_peak_mm=cruise_peak, stop_peak_mm=stop_peak,
                                            passed=bool(cruise_peak <= 1. and stop_peak < 1.))
        elif 'turn_peak_mm' in cycles[0]:
            turn_peak = max(c['turn_peak_mm'] for c in cycles)
            result['acceptance_1mm'] = dict(turn_peak_mm=turn_peak, passed=bool(turn_peak < 1.))
        solver = [s[9] for s in states if s[9]]
        if solver:
            result.update(solver_p99_ms=float(np.percentile([s['solve_ms'] for s in solver], 99)),
                          solver_brakes=sum(s['state'] != 'solved' for s in solver),
                          acceleration_limited_fraction=float(np.mean([s['acceleration_limited'] for s in solver])))
        active = (t >= start) & (t <= released)
        expected = np.column_stack([np.interp(t[active], sent[:, 0], col) for col in sent[:, 2:].T])
        errors = 1000*np.linalg.norm(xyz[active]-expected, axis=1)
        result.update(rms_mm=float(np.sqrt(np.mean(errors**2))), full_peak_mm=float(errors.max()))
        if solver:
            result['solver_status_samples'] = len(solver)
            result['peak_roll_deg'] = max(abs(s['roll_deg']) for s in solver)
        result['tracking_peak_mm'] = max(c['tracking_peak_mm'] for c in cycles)
        first = (t >= start) & (t < start+1/frequency)
        initial_target = np.column_stack([np.interp(t[first], sent[:, 0], col)
                                          for col in sent[:, 2:].T])
        result['first_cycle_peak_mm'] = 1000*np.linalg.norm(xyz[first]-initial_target, axis=1).max()
        result['max_feedback_gap_ms'] = 1000*float(np.diff(t[(t >= start) & (t <= released)]).max())
        result['max_marker_gap_ms'] = 1000*float(np.diff(sent[:, 0]).max())
        result['steady_tracking_1mm_pass'] = bool(result['tracking_peak_mm'] <= 1. and
                                                  result['release_error_mm'] <= 1. and
                                                  result['guard_states'] == ['running'])
        result['tracking_1mm_pass'] = bool(result['steady_tracking_1mm_pass'] and
                                           result['first_cycle_peak_mm'] <= 1. and result['full_peak_mm'] <= 1. and
                                           result['max_feedback_gap_ms'] <= 50 and result['max_marker_gap_ms'] <= 80)
        # Baseline is the JTC reference; MIT is the actual Guard dispatch stream.
        # Exclude activation/release, and do not differentiate across missing samples.
        velocity_source = velocity_packets if config.get('joint_command_mode') == 'mit_tracking' else joint_references
        if velocity_source:
            records = np.asarray(velocity_source)
            records = records[(records[:, 0] >= start+1/frequency) & (records[:, 0] < start+6/frequency)]
            dt = np.diff(records[:, 0])
            if len(dt) < 3 or np.any(dt <= 0):
                raise RuntimeError('速度记录不足或逆序')
            accel = np.diff(records[:, 1:], axis=0)/dt[:, None]
            valid = (dt[:-1] < .05) & (dt[1:] < .05)
            jerk = np.diff(accel, axis=0)[valid]/(.5*(dt[:-1]+dt[1:])[valid, None])
            peaks = np.max(np.abs(jerk), axis=1)
            result.update(velocity_source='guard_mit' if config.get('joint_command_mode') == 'mit_tracking' else 'jtc_reference',
                          acceleration_peak_rad_s2=float(np.max(abs(accel))),
                          jerk_p95_rad_s3=float(np.percentile(peaks, 95)),
                          jerk_peak_rad_s3=float(peaks.max()))
        elif config.get('joint_jerk_limit'):
            raise RuntimeError('未收到 MIT 速度指令')
        if motion != 'translation':
            at_release = Rotation.from_quat(measured_quats[int(np.searchsorted(t, released+3.))])
            result['release_angle_error_deg'] = float(np.rad2deg((Rotation.from_quat(goal[3:]).inv()*at_release).magnitude()))
        (directory/'result.json').write_text(json.dumps(result, indent=2))
        print(profile, algorithm, np.median([c.get('lag_ms', c.get('angular_lag_ms')) for c in cycles]),
              np.median([c['p95_mm'] for c in cycles]), flush=True)
    finally:
        trace = dict(velocity_packets=velocity_packets, joint_velocity_reference=joint_references, measured_quats=measured_quats, target_quats=target_quats, joints_fk=samples, marker=events, jog=jogs, states=states, requested_linear_twist=twists,
                     state_columns=['event_stamp', 'guard_state', 'pause_cause', 'reachability', 'target_revision',
                                    'execution_feedback', 'approved_revision', 'approved_tcp_m', 'servo_code', 'task_priority', 'motion_diagnostics'])
        try:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            child.wait(timeout=40)
        finally:
            p.destroy_node()
            (directory/'trace.json').write_text(json.dumps(trace))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion', choices=('translation','rotation','combined','drag','step','cruise','smooth_stop','variable'), default='translation')
    parser.add_argument('--profiles', nargs='+', choices=PROFILES, default=list(PROFILES))
    parser.add_argument('--algorithms', nargs='+', choices=['pi','feedforward_p','bs','candidate','velocity','predictive','normal'],
                        default=['pi','feedforward_p'])
    parser.add_argument('--tcp-file', type=Path)
    parser.add_argument('--effector-type', choices=['d405_connector'], help='使用 D405 仿真装配与默认孔心')
    parser.add_argument('--candidate-config', type=Path)
    parser.add_argument('--speed-scale', type=float, default=.5)
    parser.add_argument('--drag-scale', type=float, default=1.)
    args = parser.parse_args()
    if not .1 <= args.speed_scale <= 1 or not np.isfinite(args.drag_scale) or args.drag_scale <= 0:
        parser.error('invalid speed or drag scale')
    if 'candidate' in args.algorithms and not args.candidate_config:
        parser.error('candidate requires --candidate-config')
    if os.environ.get('ROS_DOMAIN_ID') not in ('93', '94'):
        parser.error('use isolated simulation domain 93 or 94')
    root = ROOT/'outputs/servo_tracking'/f'position_trial_{time.time_ns()}'
    print(root, flush=True)
    rclpy.init()
    try:
        for profile in args.profiles:
            for algorithm in args.algorithms:
                run(root/profile/algorithm, algorithm, profile, args.motion, args.candidate_config, args.speed_scale,
                    args.drag_scale, args.tcp_file, args.effector_type)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
