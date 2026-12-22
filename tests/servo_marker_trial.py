"""Replay the moving board's work point through the standalone RViz marker, sim only."""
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
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import InteractiveMarkerFeedback as Marker
from piper_servo_tracking.msg import SimTrackingFrame, SimTrackingResult

from scripts.task.servo_tracking.core import JOINTS, RobotModel
from scripts.task.servo_tracking.node import pose_message, pose_values
from scripts.task.visual_servo.scene import demo_offset
from tests.servo_position_trial import Probe, ROOT


def workpoint(initial, t):
    # The controller receives only sampled poses. Tilt changes the work point
    # through a 150 mm standoff. Tool-axis roll is free in position-normal.
    offset = demo_offset(t, dynamic=True)
    start = Rotation.from_quat(initial[3:]).as_matrix()
    orientation = start @ offset[:3, :3]
    xyz = initial[:3]+start @ offset[:3, 3]+.15*(start[:, 2]-orientation[:, 2])
    return np.r_[xyz, Rotation.from_matrix(orientation).as_quat()]


def stamp(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def audit_pairs(paired, samples, normals, goal, normal, measured):
    """Check the two RViz robots against independent mouse and joint streams."""
    feedback = {row[0]: row[1:] for row in measured}
    wrong = sum(row[0] not in feedback or not np.array_equal(row[10:], feedback[row[0]])
                for row in paired)
    # Ignore free roll. For repeated poses choose the closest sample in time.
    same = ((np.linalg.norm(goal[:, None, :3]-samples[None, :, 1:4], axis=2) < 1e-9)
            & (np.linalg.norm(normal[:, None, :]-normals[None, :, :], axis=2) < 1e-9))
    age = (np.array([r[0] for r in paired])[:, None]-samples[None, :, 0])*1e-6
    matched = same.any(axis=1)
    index = np.argmin(np.where(same, abs(age), np.inf), axis=1)[matched]
    ages = age[matched, index]
    return dict(feedback_mismatches=wrong, unmatched_inputs=int((~matched).sum()),
                input_order_errors=int(np.sum(np.diff(index) < 0)),
                sample_age_median_ms=float(np.median(ages)) if ages.size else None,
                sample_age_max_abs_ms=float(np.max(abs(ages))) if ages.size else None)


def score(model, inputs, measured, frames, displays):
    samples = np.asarray(inputs)
    start, end = samples[0, 0], samples[-1, 0]
    t = (samples[:, 0]-start)*1e-9
    q = np.asarray(measured)
    ts = (q[:, 0]-start)*1e-9
    run = (q[:, 0] >= start) & (q[:, 0] <= end)
    tcp = model.transforms(q[:, 1:])
    drag = ts[run]

    def desired(times):
        return np.column_stack([np.interp(times, t, col) for col in samples[:, 1:4].T])

    def stats(errors):
        return {'p95': float(np.percentile(errors, 95)), 'peak': float(np.max(errors))}

    def distances(x):
        return np.linalg.norm(x, axis=1)*1000.

    actual = tcp[run, :3, 3]
    # The fitted shift is diagnostic only. All errors use the original stamps.
    lag = minimize_scalar(lambda s: np.mean((desired(drag-s)-actual)**2),
                          bounds=(-.6, .6), method='bounded').x
    position = distances(desired(drag)-actual)
    normals = Rotation.from_quat(samples[:, 4:]).as_matrix()[:, :, 2]
    z = np.column_stack([np.interp(drag, t, col) for col in normals.T])
    z /= np.linalg.norm(z, axis=1)[:, None]
    angle = np.rad2deg(np.arccos(np.clip(np.sum(z*tcp[run, :3, 2], axis=1), -1., 1.)))
    after = distances(tcp[ts > t[-1], :3, 3]-samples[-1, 1:4])
    shown = [r for r in displays if start <= r[0] <= end]
    if not shown or not len(after):
        raise RuntimeError('RViz 或停车反馈缺失')
    paired = [r for r in shown if r[1] and r[0] in frames]
    if not paired:
        raise RuntimeError('缺少可比对的 RViz 帧')
    yellow = model.transforms(np.array([r[4:10] for r in paired]))
    solid = model.transforms(np.array([r[10:] for r in paired]))
    goal = np.array([frames[r[0]] for r in paired])
    preview = distances(yellow[:, :3, 3]-goal[:, :3])
    panel = distances(solid[:, :3, 3]-goal[:, :3])
    normal = Rotation.from_quat(goal[:, 3:]).as_matrix()[:, :, 2]
    direction = 2.*np.arcsin(np.clip(.5*np.linalg.norm(yellow[:, :3, 2]-normal, axis=1), 0., 1.))
    return dict(**audit_pairs(paired, samples, normals, goal, normal, measured),
                continuous_fk_mm=stats(position), normal_deg=stats(angle), phase_ms=1000.*lag,
                release_peak_mm=float(after.max()), settled_mm=float(after[-1]),
                samples=len(actual), drag_frames=len(shown), solved=sum(r[1] for r in shown),
                paired=len(paired), ghost_fk_mm=stats(preview), ghost_normal_rad_max=float(direction.max()),
                latest_marker_vs_feedback_mm=stats(panel),
                panel_discrepancy_mm=float(np.max(abs(panel-[r[2] for r in paired]))),
                max_input_gap_ms=float(np.diff(t).max()*1e3),
                max_feedback_gap_ms=float(np.diff(drag).max()*1e3))


def run(scale, abrupt, directory):
    child = subprocess.Popen([sys.executable, 'scripts/task/servo_tracking/run.py',
                              '--mode', 'sim', '--velocity-servo', '--predictive',
                              '--task-space', 'position-normal', '--nullspace',
                              '--effector-type', 'd405_connector'], cwd=ROOT, start_new_session=True)
    p = Probe(child)
    model, inputs, measured, displays, frames = [], [], [], [], {}
    ns = '/piper_servo/'
    states = []
    p.create_subscription(String, ns+'status', lambda m: states.append([time.time(), json.loads(m.data)]), 10)

    def feedback(m):
        measured.append([stamp(m), *[m.position[m.name.index(k)] for k in JOINTS]])

    def view(m):
        if m.reference == SimTrackingFrame.MARKER and m.has_target:
            frames[stamp(m)] = pose_values(m.marker).tolist()

    def rendered(m):
        displays.append([stamp(m), m.solved, m.position_error_mm, m.normal_error_deg, *m.target, *m.feedback])

    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        p.create_subscription(String, ns+'robot_description', lambda m: model.append(RobotModel(m.data)), qos)
        p.create_subscription(JointState, ns+'commanded_joint_states', feedback, 20)
        p.create_subscription(SimTrackingFrame, ns+'sim/tracking_reference', view, 20)
        p.create_subscription(SimTrackingResult, ns+'sim/displayed_tracking', rendered, 5)
        markers = p.create_publisher(Marker, ns+'target/feedback', 10)
        speed = p.create_publisher(Float64, ns+'speed_scale', 1)
        stop = p.create_client(Trigger, ns+'stop')
        p.wait(lambda: model and measured and displays and p.status.get('sim_tracking_display')
               and p.status.get('mode') == p.guard.get('mode') == 'sim' and p.status.get('feedback_accepted')
               and p.start.service_is_ready() and markers.get_subscription_count() and speed.get_subscription_count()
               and p.count_publishers(ns+'guard/status') == p.count_publishers(ns+'status') == 1, 45, '五维仿真')
        p.owns = True
        p.wait_marker_ready()
        speed.publish(Float64(data=scale))
        p.wait(lambda: p.status.get('speed_scale') == scale, 4, '倍率生效')
        future = p.start.call_async(Trigger.Request())
        p.wait(future.done, 5, '开启跟踪')
        if not future.result().success:
            raise RuntimeError(future.result().message)
        p.wait(lambda: p.guard.get('state') == 'running' and p.status.get('active'), 6, 'Guard')
        initial = model[0].pose(measured[-1][1:])

        def send(kind, pose):
            msg = Marker()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = p.get_clock().now().to_msg()
            msg.client_id, msg.marker_name, msg.control_name = 'marker_trial', 'tcp_target', ''  # programmatic XYZ + normal
            msg.event_type, msg.pose = kind, pose_message(pose)
            inputs.append([stamp(msg), *pose])
            markers.publish(msg)

        send(Marker.MOUSE_DOWN, initial)
        duration = 16 if abrupt else 17
        start = inputs[0][0]*1e-9
        for i in range(1, duration*30+1):
            p.wait(lambda: time.time() >= start+i/30., 2, '目标采样')
            if i > 10 and not p.status.get('marker_dragging'):
                raise RuntimeError('未收到拖动按下事件')
            if p.guard.get('state') != 'running' or not p.status.get('active'):
                raise RuntimeError(str(p.guard))
            t = min(time.time()-start, duration)
            # Same first 16 s. Optional one-second phase ramp to rest.
            goal = workpoint(initial, t-.5*max(0., t-16.)**2)
            send(Marker.POSE_UPDATE, goal)
        send(Marker.MOUSE_UP, goal)
        p.wait(lambda: measured[-1][0] >= inputs[-1][0]+3*10**9, 5, '停车反馈')
        result = score(model[0], inputs, measured, frames, displays)
        result.update(speed_scale=scale, abrupt=abrupt, final_guard=p.guard.get('state'))
        result['display_pass'] = bool(result['drag_frames'] == result['solved'] == result['paired']
                                      and not result['feedback_mismatches']
                                      and not result['unmatched_inputs'] and not result['input_order_errors']
                                      and result['sample_age_max_abs_ms'] <= 80.
                                      and result['ghost_fk_mm']['peak'] <= .001
                                      and result['ghost_normal_rad_max'] <= 1e-5
                                      and result['panel_discrepancy_mm'] <= .001)
        result['pass_1mm'] = bool(result['continuous_fk_mm']['peak'] <= 1. and result['release_peak_mm'] <= 1.
                                 and result['max_input_gap_ms'] <= 80. and result['max_feedback_gap_ms'] <= 50.
                                 and result['final_guard'] in ('running', 'holding'))
        (directory/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result, indent=2))
        future = stop.call_async(Trigger.Request())
        p.wait(future.done, 4, '停止')
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=40)
        finally:
            p.destroy_node()
            (directory/'trace.json').write_text(json.dumps(dict(inputs=inputs, measured=measured,
                                                                frames=frames, displays=displays, states=states)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed-scale', type=float, default=.5)
    parser.add_argument('--abrupt', action='store_true', help='第 16 秒直接松手，省略最后 1 秒减速')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') not in ('93', '94') or not .1 <= args.speed_scale <= 1.:
        parser.error('仅限隔离仿真域 93 或 94，速度倍率范围 0.1–1')
    path = ROOT/'outputs/servo_tracking'/f'marker_trial_{time.time_ns()}'
    path.mkdir(parents=True)
    print(path, flush=True)
    rclpy.init()
    try:
        run(args.speed_scale, args.abrupt, path)
    finally:
        rclpy.try_shutdown()
