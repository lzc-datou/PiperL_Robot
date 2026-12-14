"""Evaluate the local null-space velocity on recorded boundary postures, without ROS or CAN I/O."""
from pathlib import Path
import argparse
import json
import re
from types import SimpleNamespace

import numpy as np

from servo_tracking.task_priority import TaskPriority
from scripts.task.visual_servo.constrained_control import VisualQP
from servo_tracking.core import RobotModel, load_config
from scripts.task.visual_servo.roll_relief import RollRelief
from scripts.task.visual_servo.visibility import BoardView
from scripts.task.visual_servo.velocity import stopping_envelope, tracking_step

ROOT = Path(__file__).resolve().parents[1]


def probe_path(model, config, info, q, direction, predictive=False, joint_qp=False):
    """Matched short differential IK paths, with a synthetic 60 mm square and simulation optics."""
    camera = SimpleNamespace(k=[620.,0.,320.,0.,620.,240.,0.,0.,1.], d=[0.]*5,
                             distortion_model='plumb_bob', width=640, height=480)
    visual = info['visual']
    view = BoardView(camera, np.asarray(info['extrinsic']['work_tcp_T_camera']), visual)
    start = model.transforms(q)[0]
    corners = np.array([[x,y,visual['distance_m']] for x in (-.03,.03) for y in (-.03,.03)])
    corners = corners @ start[:3,:3].T+start[:3,3]
    task = direction*.04*model.jacobian(q)[:,3]
    relief = RollRelief()
    controller = VisualQP if joint_qp else TaskPriority
    controls = [controller(), controller()] if predictive or joint_qp else [None, None]
    brakes, qp_ticks = 0, 0
    states = [q.copy(), q.copy()]
    margin, position, tilt, active = np.inf, 0., 0., 0
    for t in np.arange(0., 1.5, .01):
        for i, joints in enumerate(states):
            pose = model.transforms(joints)[0]
            axis = pose[:3,2]
            requested = task*np.sin(np.pi*t/1.5)**2
            actual = model.pose(joints)
            step, _ = tracking_step(joints, requested, model, config, .5,
                moving_goal=(actual, actual, requested) if joint_qp else None,
                view_constraint=(view, corners) if joint_qp else None,
                normal_axis=axis, priority=controls[i], relief=relief if i else None,
                envelope=stopping_envelope(joints, model, config,
                    j4_reserve=np.deg2rad(visual['j4_brake_reserve_deg'])))
            factor = view.joint_scale(corners, model.pose(joints), model.jacobian(joints) @ step)
            if i:
                active += int(relief.reason == 'active')
                margin = min(margin, view.margin(view.project(corners, pose @ view.ec)[0]))
            if joint_qp and np.any(requested):
                qp_ticks += int(controls[i].metrics.get('solver') == 'joint_qp')
                brakes += int(controls[i].metrics.get('state') != 'solved')
            if predictive or joint_qp:
                controls[i].previous = factor*step
            joints += .01*factor*step
            model.check_joints(joints)
        a, b = model.transforms(states)
        position = max(position, np.linalg.norm(a[:3,3]-b[:3,3]))
        tilt = max(tilt, np.linalg.norm(np.cross(a[:3,2],b[:3,2])))
    return dict(qp_ticks=qp_ticks, solver_brakes=brakes, active_steps=active, j4_gain_deg=float(np.rad2deg(direction*(states[0][3]-states[1][3]))),
                position_delta_mm=float(position*1000), tilt_delta_deg=float(np.rad2deg(np.arcsin(tilt))),
                min_margin_px=float(margin) if np.isfinite(margin) else None)


def evaluate(directory, predictive=False, joint_qp=False):
    info = json.loads((directory/'configuration.json').read_text())
    urdf = next((ROOT/'piperl_ws/src').rglob('piper_l_description.urdf'))
    model = RobotModel(urdf.read_text(), tip='link6', tip_offset=info['tcp_offset'])
    config = load_config(ROOT/'scripts/task/servo_tracking/config/config.yaml', directory.resolve()/'control.yaml')
    if predictive or joint_qp:
        config['control'].update(hierarchical_ik=True, independent_braking=True)
    events = re.findall(r'\[(\d+\.\d+)\].*servo_backend\]: J4 (上|下)限', (directory/'stack.log').read_text())
    ticks = [json.loads(line) for line in (directory/'control_ticks.jsonl').open()]
    records = []
    for ts, side in events:
        r = min(ticks, key=lambda row: abs(row['feedback_stamp']-float(ts)))
        q = np.asarray(r['joints_rad'])
        direction = 1 if side == '上' else -1
        # This local sensitivity test uses the identical small probe on both
        # sides, not a stored command after the safety hold has already fired.
        nominal = np.zeros(6)
        nominal[3] = direction*.04
        jac = model.jacobian(q)
        rotation = model.transforms(q)[0][:3, :3]
        low = q-model.lower-config['joint_margin']
        high = model.upper-q-config['joint_margin']
        reserve = np.deg2rad(info['visual']['j4_brake_reserve_deg'])
        low[3] -= reserve
        high[3] -= reserve
        backward = np.clip(low/config['trajectory_horizon'], 0., 1.)
        forward = np.clip(high/config['trajectory_horizon'], 0., 1.)
        relief = RollRelief()
        if nominal[3] > forward[3] or nominal[3] < -backward[3]:
            records.append(dict(stamp=ts, status='already_limited'))
            continue
        step = relief.solve(nominal, jac, rotation, -backward, forward, low, high, config, .5)
        residual = jac @ (step-nominal)
        records.append(dict(stamp=ts, status=relief.reason, path=probe_path(model, config, info, q, direction, predictive, joint_qp), J4_deg=float(np.rad2deg(q[3])),
            inward_delta_rad_s=float(direction*(nominal[3]-step[3])),
            position_rate_error_mps=float(np.linalg.norm(residual[:3])),
            tilt_rate_error_rad_s=float(np.linalg.norm(rotation[:, :2].T @ residual[3:]))))
    return records


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--predictive', action='store_true')
    parser.add_argument('--joint-qp', action='store_true')
    args = parser.parse_args()
    print(json.dumps(evaluate(args.directory, args.predictive, args.joint_qp), indent=2))
