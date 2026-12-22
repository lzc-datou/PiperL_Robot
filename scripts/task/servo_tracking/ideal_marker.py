"""Mouse-driven 200 Hz position simulation with no driver, camera or command topic."""
import argparse
import gc
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.common.servo.clearance import ConnectorProbe
from scripts.task.common.servo.controller import FiveAxisController
from scripts.task.common.servo.executor import DT, HZ
from scripts.task.common.servo.geometry import matrix
from scripts.task.common.servo.joint_velocity import movej_position
from scripts.task.common.servo.qp import KinematicsCache
from scripts.task.common.servo.task_priority import normal_error
from scripts.task.common.servo.timing import CycleTiming
from scripts.task.common.servo_sim import Inspector, configure_ideal, robot_description

from .core import RobotModel, load_config
from .marker_target import MarkerMotion, manual_pose


def marker_config():
    root = Path(__file__).parent/'config'
    cfg = load_config(root/'config.yaml', root/'control_velocity.yaml')
    configure_ideal(cfg)
    cfg['simulation_joint_coordinates'] = 'driver'
    ctrl = cfg['control']
    ctrl.update(linear_acceleration=.55, angular_acceleration=np.deg2rad(65.),
                hierarchical_ik=True, independent_braking=True, adaptive_estimator=True,
                acceleration_feedforward=True, position_normal=True, nullspace=True)
    ctrl['gains']['feedforward_p']['orientation_gain'] = 4.
    return cfg


def endpoint(model, q, target, margin):
    """Check the local 5-D branch without using the display solution as a command."""
    guess = q.copy()
    for _ in range(16):
        actual = model.pose(guess)
        point = target[:3]-actual[:3]
        swing = normal_error(target, actual)
        if np.linalg.norm(point) < 1e-6 and np.linalg.norm(swing) < 1e-5:
            model.check_joints(guess, margin)
            return guess
        jac = model.jacobian(guess)
        tangent = matrix(actual)[:3, :2].T
        task = np.vstack((jac[:3], tangent @ jac[3:]))
        angular = tangent @ swing
        step = task.T @ np.linalg.solve(task @ task.T+1e-8*np.eye(len(task)), np.concatenate((point, angular)))
        guess += step/max(1., np.max(abs(step))/.2)
    raise ValueError('当前分支未找到可达的五维目标')


class MarkerPlant:
    def __init__(self, config, model, probe, inspector, *, center_hold=True):
        self.config, self.model, self.probe = config, model, probe
        self.inspector, self.center_hold = inspector, center_hold
        self.bounds = np.array([-.7, -.7, -.2]), np.array([.7, .7, .85])
        self.q = movej_position(self.config['initial_joints'], self.model.lower, self.model.upper)
        self.tick = 0
        self.reset()
        self.probe.prime(self.q)
        self.tcp = self.inspector.check(self, self.q, self.handle)

    @classmethod
    def create(cls, robot, output):
        inspector = Inspector(robot, output)
        urdf = robot.robot_description['robot_description']
        model = KinematicsCache(RobotModel(urdf))
        probe = ConnectorProbe(urdf, robot.robot_description_semantic['robot_description_semantic'])
        try:
            return cls(marker_config(), model, probe, inspector)
        except Exception:
            probe.close()
            raise

    def reset(self):
        self.control = FiveAxisController(self.config, self.model, self.probe, self.bounds, np.deg2rad(2.),
                                          center_hold=self.center_hold)
        self.motion = MarkerMotion()
        self.handle = self.model.pose(self.q)
        self.revision = 0
        self.target = None

    def step(self, event=None, *, view_constraint=None, roll_reference=None):
        """Advance one simulation tick, using at most one fresh input sample."""
        now = 1.+self.tick*DT
        self.tick += 1
        if event is not None:
            proposed, name, dragging = event
            pose = manual_pose(self.handle, proposed, name)
            guess = endpoint(self.model, self.q, pose, self.config['joint_margin'])
            self.inspector.check(self, guess, pose, stage='鼠标目标')
            self.handle = pose
            self.revision += 1
            self.target = self.motion.update(pose, now, self.revision, dragging)
        elif self.target is None or now > self.target.valid_until:
            # A stationary marker is a latched, previously checked setpoint.
            # Expiry only retires the motion fit. Never refresh a drag velocity.
            self.target = self.motion.update(self.handle, now, self.revision, False)
        command = self.control.step(self.q, self.target, now, view_constraint=view_constraint,
                                    roll_reference=self.handle if roll_reference is None else roll_reference)
        self.tcp = self.inspector.check(self, command, self.handle)
        if roll_reference is not None:
            self.inspector.record_roll(roll_reference, self.model.pose(command))
        self.probe.prepare(command)
        self.q = command
        return self.q


def run(output, view, *, control_cpu=None):
    robot = robot_description(d405_front_tcp())
    plant = MarkerPlant.create(robot, output)
    timing = CycleTiming()
    events = []
    try:
        # Collect setup objects before starting the simulation clock. Leave GC enabled.
        gc.collect()
        view.fk = plant.model.pose
        view.start(robot, output, 0., 0., HZ, None, (0., plant.q, plant.handle))
        timing.bind(control_cpu)
        while True:
            t = plant.tick*DT
            view.wait(t)
            timing.start(view.deadline)
            event, reset = view.consume()
            if reset:
                plant.reset()
            try:
                plant.step(event)
            except ValueError as exc:
                # This is a discrete simulation. Do not commit a failed step.
                view.reject(str(exc))
                plant.reset()
            view.update((t, plant.q, plant.handle))
            timing.finish()
            if event is not None:
                events.append(timing.samples['response'][-1])
    finally:
        timing.restore()
        plant.probe.close()
        timing.report()
        report = timing.summary()
        report.update(ticks=len(timing.samples['cycle']), input_ticks=len(events), control_cpu=control_cpu)
        if events:
            report['input_response_ms_p50_p99_max'] = np.percentile(events, [50, 99, 100]).tolist()
            report['input_over_5ms'] = int(np.count_nonzero(np.asarray(events) > DT*1000))
        (output/'timing.json').write_text(json.dumps(report, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-cpu', type=int, help='可选，固定控制线程到指定逻辑 CPU')
    args = parser.parse_args()
    from .marker_view import MarkerView
    output = Path('outputs/tasks/servo_tracking/ideal_200hz')/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True)
    view = MarkerView()
    print('五维 MoveJ 纯仿真，拖动目标球或箭头平移，转动两环调向。', output, flush=True)
    try:
        run(output, view, control_cpu=args.control_cpu)
    except (InterruptedError, KeyboardInterrupt):
        print(f'已停止仿真，RViz 黄模解算成功 {view.solved}/{view.shown}')
    finally:
        view.close()


if __name__ == '__main__':
    main()
