"""Paired local solves at recorded poses on real pre-brake windows. No ROS or CAN."""
import argparse
import json
from pathlib import Path

import numpy as np
from moveit_configs_utils import MoveItConfigsBuilder
from scripts.piperl.robot_model import configure_robot_description
from servo_tracking.clearance import ConnectorProbe
from servo_tracking.core import RobotModel, load_config
from scripts.task.visual_servo.constrained_control import VisualQP
from scripts.task.visual_servo.roll_relief import RollRelief
from scripts.task.visual_servo.velocity import stopping_envelope, tracking_step

ROOT = Path(__file__).resolve().parents[1]


def replay(rows, model, config, reserve, preview, optimize, probe):
    anchor, measured = rows[0], None
    qp = VisualQP()
    qp.preview_braking = preview
    qp.previous = np.array(rows[0]['jog_rad_s'])
    relief = RollRelief() if optimize else None
    brakes = active = limited = 0
    errors, failures = [], []
    for last, row in zip(rows, rows[1:]):
        dt = row['command_stamp']-last['command_stamp']
        task = row['task_priority']
        velocity = np.asarray(task['task_request'])
        q = np.asarray(row['joints_rad'])
        elapsed = row['feedback_stamp']-anchor['feedback_stamp']
        if elapsed >= .5/config['rate']:
            measured = (q-anchor['joints_rad'])/elapsed
            anchor = row
        motion = []
        age = row['command_stamp']-anchor['feedback_stamp']
        if measured is not None and 0 <= age < config['command_timeout']:
            motion.append((np.asarray(anchor['joints_rad']), measured, config['command_timeout']+age))
        endpoint = row.get('endpoint')
        ref = None
        if endpoint:
            ref = np.asarray(endpoint['positions'])
            motion.append((ref, np.asarray(endpoint['velocities']),
                           2./config['rate']+row['command_stamp']-endpoint['received_ros']))
        pose = model.pose(q)
        axis = model.transforms(q)[0][:3, 2]
        envelope = stopping_envelope(q, model, config, j4_reserve=reserve,
                                     motion=motion, reference=ref)
        qp.metrics = {}
        step, _ = tracking_step(q, velocity, model, config, row['speed_scale'],
            moving_goal=(pose, pose, velocity), normal_axis=axis, priority=qp,
            relief=relief, period=dt, envelope=envelope, clearance=probe.sample(q))
        brakes += int(qp.metrics.get('state') == 'brake')
        if qp.metrics.get('state') == 'brake':
            failures.append(dict(reason=qp.metrics['reason'], stamp=row['command_stamp'],
                                 bounds=qp.metrics.get('bounds')))
        active += int(bool(relief and qp.metrics and relief.reason == 'active'))
        limited += int(qp.metrics.get('proactive_limit', False))
        errors.append(np.linalg.norm(model.jacobian(q)[:3]@step-velocity[:3]))
        qp.previous = step.copy()

    return dict(brakes=brakes, failures=failures, proactive=limited, active=active,
                request_error_p95_mm_s=float(np.percentile(errors,95)*1000))


def evaluate(folder):
    cfg = json.loads((folder/'configuration.json').read_text())
    description = configure_robot_description(
        MoveItConfigsBuilder('agx_arm', package_name='agx_arm_moveit'),
        arm_type='piper_l', effector_type='d405_connector', real_model=True,
        tcp_offset=cfg['tcp_offset']).to_moveit_configs()
    urdf = description.robot_description['robot_description']
    srdf = description.robot_description_semantic['robot_description_semantic']
    model = RobotModel(urdf)
    config = load_config(ROOT/'scripts/task/servo_tracking/config/config.yaml', folder.resolve()/'control.yaml')
    reserve = np.deg2rad(cfg['visual']['j4_brake_reserve_deg'])
    with (folder/'control_ticks.jsonl').open() as log:
        rows = list(map(json.loads, log))
    with (folder/'execution_endpoint.jsonl').open() as log:
        endpoints = sorted(map(json.loads, log), key=lambda x: x['received_ros'])
    index = -1
    for r in rows:
        while index+1 < len(endpoints) and endpoints[index+1]['received_ros'] <= r['command_stamp']:
            index += 1
        if index >= 0 and endpoints[index]['guard_epoch'] == r['guard_epoch'] and (
                r['command_stamp']-endpoints[index]['received_ros'] < config['command_timeout']):
            r['endpoint'] = endpoints[index]
    probe = ConnectorProbe(urdf, srdf)
    # Include a representative active interval even if no QP brake occurred.
    active = np.array([r.get('roll_relief_state') == 'active' for r in rows], dtype=int)
    end = int(np.argmax(np.convolve(active, np.ones(60), mode='full')[:len(rows)])) if active.any() else -1
    windows = []
    for i, row in enumerate(rows):
        conflict = (row.get('task_priority') or {}).get('conflict_joints')
        if not conflict and i != end:
            continue
        first = i
        while first > max(0, i-60):
            prev = rows[first-1]
            if (not 0 < rows[first]['command_stamp']-prev['command_stamp'] <= .04
                    or prev['guard_epoch'] != row['guard_epoch']
                    or not (prev.get('task_priority') or {}).get('task_request')):
                break
            first -= 1
        window = dict(joints=conflict, ticks=i-first, stamp=row['command_stamp'],
                      recorded_active=int(active[first+1:i+1].sum()))
        if first < i:
            for key, preview, optimize in [('original', False, True), ('preview', True, True),
                                           ('no_relief', True, False)]:
                probe.anchor = None
                window[key] = replay(rows[first:i+1], model, config, reserve, preview, optimize, probe)
        windows.append(window)
    return windows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sessions', type=Path, nargs='+')
    print(json.dumps({d.name: evaluate(d) for d in parser.parse_args().sessions}, indent=2))
