"""P3: causal 100 Hz kinematic diagnostic, without ROS, JTC, CAN or devices."""
import argparse
import json
from pathlib import Path

from scripts.task.common.servo_sim import robot_description
import numpy as np
from sensor_msgs.msg import CameraInfo

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.common.aruco import square_corners
from scripts.task.visual_servo import sim_trajectory
from scripts.task.visual_servo.constrained_control import KinematicsCache, VisualQP
from scripts.task.visual_servo.exposure_control import ExposureController
from scripts.task.visual_servo.geometry import (CameraTarget, TargetContinuity, TargetGeometry,
                                               calibration, matrix, settings)
from scripts.task.visual_servo.roll_relief import RollRelief
from scripts.task.visual_servo.sim_rgb import d405
from scripts.task.visual_servo.velocity import stopping_envelope, tracking_step
from scripts.task.visual_servo.visibility import BoardView
from servo_tracking.clearance import ConnectorProbe
from servo_tracking.core import RobotModel, load_config
from tests.visual_s2r import CONFIG

SCENES = ('still', 'micro', 'translate', 'tilt', 'reversal', 'combined',
          'smooth_translate', 'circle', 'smooth_reversal', 'smooth_combined')


def setup(robot=None):
    visual = settings(CONFIG/'pnp_current_sim.yaml')
    visual['feedforward_gain'] = visual['mit_feedforward_gain']
    config = load_config(visual['servo_config'], CONFIG/'control_velocity.yaml')
    ctrl = config['control']
    ctrl.update(hierarchical_ik=True, independent_braking=True, adaptive_estimator=True,
                acceleration_feedforward=True, tracking_response_s=0.)
    ctrl['gains']['feedforward_p']['orientation_gain'] = visual['sim_normal_gain']
    for key, cap in (('linear_speed', visual['linear_speed_mps']),
                     ('angular_speed', np.deg2rad(visual['angular_speed_deg_s'])),
                     ('linear_acceleration', visual['linear_acceleration_mps2']),
                     ('angular_acceleration', np.deg2rad(visual['angular_acceleration_deg_s2']))):
        ctrl[key] = cap if ctrl[key] is None else min(ctrl[key], cap)
    tcp = d405_front_tcp()
    if robot is None:
        robot = robot_description(tcp)
    urdf = robot.robot_description['robot_description']
    probe = ConnectorProbe(urdf, robot.robot_description_semantic['robot_description_semantic'])
    ec, _, _ = calibration(visual, None, sim=True, work_offset=tcp, urdf=urdf)
    return visual, config, ec, KinematicsCache(RobotModel(urdf)), probe


def simulate(visual, config, ec, model, probe, scenario, scale, target_rate=1.):
    q = np.array(config['initial_joints'], dtype=float)
    base = matrix(model.pose(q))
    dt = 1./config['rate']
    distance = visual['distance_m']
    cam = d405()
    info = CameraInfo(width=cam.width, height=cam.height, distortion_model='plumb_bob',
                      k=cam.matrix.ravel().tolist(), d=cam.distortion.tolist())
    view = BoardView(info, ec, visual)
    controller = ExposureController(config['control'], nominal_period=dt)
    controller.prediction_gain = visual.get('metric_prediction_gain')
    qp, relief = VisualQP(), RollRelief()
    geometry, continuity = TargetGeometry(visual, ec), TargetContinuity(visual)
    continuity.metric.set_speed_scale(scale)
    profile = sim_trajectory.load()['profiles'][scenario]
    end = sim_trajectory.trial_duration(profile, 1)/target_rate
    errors, angles, joints = [], [], []
    brakes = active = 0
    for i in range(-round(.6/dt), int(np.ceil(end/dt))):
        t = i*dt
        actual = model.pose(q)
        be = matrix(actual)
        # Only the current scene pose is projected. No future samples, rates
        # or trajectory parameters are available to the tracking controller.
        board = base @ sim_trajectory.offset_at(max(t, 0.)*target_rate, profile)
        board[:3, 3] += distance*base[:3, 2]
        bg = np.linalg.solve(be @ ec, board)
        corners = square_corners(.060) @ (bg[:3, :3] @ np.diag([1., -1., -1.])).T + bg[:3, 3]
        sample = CameraTarget(bg[:3, 3], bg[:3, 2], corners=corners)
        stamp = t+1.
        goal = continuity.update(geometry.measure(be, sample), stamp)
        if goal is None:
            raise ValueError('理想位姿对照触发跳变保护')
        metric = continuity.metric
        v, a, angular = metric.feedforward(visual) if metric.rates is not None else (None, None, None)
        request = controller.update(goal.pose, actual, stamp, stamp, scale,
                                    actual_time=stamp, received_time=stamp,
                                    measured_target_velocity=v, measured_target_acceleration=a,
                                    measured_target_jerk=(None if metric.jerk is None else
                                                          visual['feedforward_gain']*metric.jerk),
                                    measured_rotation_motion=angular,
                                    measured_target_speed_limit=visual['feedforward_max_mps'])
        envelope = stopping_envelope(q, model, config, j4_reserve=np.deg2rad(visual['j4_brake_reserve_deg']),
                                     motion=[(q, qp.previous, config['command_timeout'])])
        qp.metrics = {}
        velocity, _ = tracking_step(q, request, model, config, scale,
            moving_goal=(goal.pose, controller.tracking_goal, controller.tracking_feedforward),
            normal_axis=be[:3, 2], priority=qp, relief=relief, period=dt, envelope=envelope,
            clearance=probe.sample(q), view_constraint=(view, goal.corners),
            workspace=None if visual['workspace_min_m'] is None else
                (np.array(visual['workspace_min_m']), np.array(visual['workspace_max_m']), actual[:3]))
        qp.previous = velocity.copy()
        controller.accept_velocity(model.jacobian(q) @ velocity)
        if i >= 0:
            target = board[:3, 3]-distance*board[:3, 2]
            errors.append(1000*np.linalg.norm(actual[:3]-target))
            angles.append(np.rad2deg(np.arccos(np.clip(be[:3, 2] @ board[:3, 2], -1., 1.))))
            joints.append(velocity)
            brakes += int(qp.metrics.get('state') == 'brake')
            active += int(relief.reason in ('active', 'avoiding'))
        # Mathematical first-order plant, zero actuator delay by construction.
        q += dt*velocity
        model.check_joints(q)
    return dict(target_rate=target_rate, speed_scale=scale, duration_s=end,
                position_rms_mm=float(np.sqrt(np.mean(np.square(errors)))),
                position_p95_mm=float(np.percentile(errors, 95)), position_max_mm=float(max(errors)),
                peak_at_s=float(dt*np.argmax(errors)), angle_max_deg=float(max(angles)),
                max_joint_speed_rad_s=float(np.max(np.abs(joints))),
                solver_brakes=brakes, relief_ticks=active, samples=len(errors))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed-scale', type=float, default=.5)
    parser.add_argument('--target-rate', type=float, default=1.,
                        help='目标时间倍率 0.1–1，仅改变仿真目标运动和计分时长')
    parser.add_argument('--scenarios', nargs='+', choices=SCENES, default=SCENES)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not .1 <= args.speed_scale <= 1. or not .1 <= args.target_rate <= 1.:
        parser.error('控制倍率和目标时间倍率须在 0.1–1')
    env = setup()
    records = {}
    try:
        for name in args.scenarios:
            records[name] = simulate(*env, name, args.speed_scale, args.target_rate)
            print(name, records[name], flush=True)
    finally:
        env[-1].close()
    if args.output:
        args.output.write_text(json.dumps(records, indent=2, allow_nan=False))
