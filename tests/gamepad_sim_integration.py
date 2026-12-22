#!/usr/bin/env python3
"""Gamepad acceptance against isolated ROS mock/Servo/guard; never a real driver.

Run through scripts/piperl/run.sh with an unused non-default ROS domain. Results
and owned-process cleanup reports are kept in a unique outputs directory.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import Float64, String, UInt64
from std_srvs.srv import SetBool, Trigger
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import ListControllers, SwitchController
from control_msgs.msg import JointJog
from trajectory_msgs.msg import JointTrajectory
from piper_servo_tracking.msg import GamepadInput
from piper_servo_tracking.srv import (GamepadCalibrationReturn, SelectGamepadControl, SelectGamepadTcp,
                                      SelectGamepadFrame, SetGamepadStep)
from scripts.piperl.simulation_zero import simulated_joints, simulation_joint6_offset
from scripts.task.servo_tracking.core import JOINTS, RobotModel
from scripts.tools.gamepad_control.workframes import WorkFrame, save_workframe
from scripts.tools.gamepad_control.core import CARTESIAN_AXES, CONTROL_MODES
from scripts.tools.gamepad_control.stack_supervisor import start_stack, stop_stack
from scripts.tools.gamepad_control.tcp_profiles import FLANGE_TCP, TcpProfile, save_tcp_profile
from tests.test_servo_tracking import URDF

DOMAIN = os.environ.get('ROS_DOMAIN_ID', '43')
ZERO = (0.,)*6


RECORDED_LIFT_DEG = [0.105, 0.196, -0.317, -11.249, 0.0, 11.328]
RECORDED_JOINTS = [0.4804018766, 0.4277801997, -0.7492523946, -0.4185823145, 1.124986876, 0.4998448445]


class Probe(Node):
    def __init__(self):
        super().__init__('gamepad_sim_integration_probe')
        self.fixture = self.create_publisher(GamepadInput, '/piper_servo/gamepad/fixture', 10)
        self.ui = self.create_publisher(Float64, '/piper_servo/gamepad/ui_heartbeat', 1)
        self.speed = self.create_publisher(Float64, '/piper_servo/gamepad/speed_scale', 1)
        self.service_clients = {name: self.create_client(Trigger, f'/piper_servo/gamepad/{name}')
                                for name in ('start', 'end', 'stop', 'recover', 'shutdown')}
        self.selection_client = self.create_client(SelectGamepadControl, '/piper_servo/gamepad/select_control')
        self.tcp_client = self.create_client(SelectGamepadTcp, '/piper_servo/gamepad/select_tcp')
        self.frame_client = self.create_client(SetBool, '/piper_servo/gamepad/use_tool_axes')
        self.work_client = self.create_client(SelectGamepadFrame, '/piper_servo/gamepad/select_frame')
        self.step_client = self.create_client(SetGamepadStep, '/piper_servo/gamepad/set_step')
        self.controller_list = self.create_client(ListControllers, '/piper_servo/controller_manager/list_controllers')
        self.parameters = self.create_client(GetParameters, '/piper_servo/gamepad_backend/get_parameters')
        self.servo_pause = self.create_client(SetBool, '/piper_servo/servo_node/pause_servo')
        self.backend = {}; self.guard = {}; self.jog = None
        self.nonzero_jogs = 0; self.trajectory_count = 0
        self.jogs = []; self.trajectories = []; self.joints = []; self.statuses = []
        self.command = {'axes': (0.,)*4, 'dpad': (0,)*4, 'lb': False, 'b': False, 'home': False}
        self.publish_fixture = True; self.last_ui = 0.; self.sequence = 0
        self.create_subscription(String, '/piper_servo/gamepad/backend_status', self.on_backend, 10)
        self.create_subscription(String, '/piper_servo/guard/status', self.on_guard, 10)
        self.create_subscription(JointJog, '/piper_servo/servo_node/delta_joint_cmds', self.on_jog, 100)
        # Observe pre-guard Servo output; the protected actuator topic has one sink.
        self.create_subscription(JointTrajectory, '/piper_servo/servo/trajectory', self.on_trajectory, 100)
        self.create_subscription(JointState, '/piper_servo/commanded_joint_states', self.on_joints, 100)
        self.create_timer(.02, self.publish_inputs)

    def on_backend(self, msg):
        self.backend = json.loads(msg.data)
        self.statuses.append((time.monotonic(), self.backend))

    def on_guard(self, msg):
        self.guard = json.loads(msg.data)

    def on_jog(self, msg):
        mapping = dict(zip(msg.joint_names, msg.velocities))
        self.jog = tuple(mapping[name] for name in JOINTS)
        self.jogs.append((time.monotonic(), self.jog))
        if np.linalg.norm(self.jog) > .0001:
            self.nonzero_jogs += 1

    def on_trajectory(self, msg):
        if msg.points:
            self.trajectory_count += 1
            self.trajectories.append((time.monotonic(), msg))

    def on_joints(self, msg):
        mapping = dict(zip(msg.name, msg.position))
        if all(name in mapping for name in JOINTS):
            self.joints.append((time.monotonic(), np.array([mapping[name] for name in JOINTS])))

    def publish_inputs(self):
        now = time.monotonic()
        if now-self.last_ui >= .04:
            self.ui.publish(Float64(data=time.time())); self.last_ui = now
        if self.publish_fixture:
            msg = GamepadInput(); msg.header.stamp = self.get_clock().now().to_msg()
            msg.guid = 'gamepad-integration-fixture'; msg.source = 'fixture'
            msg.device_name = 'isolated mock fixture'; msg.connection_type = 'fixture'
            self.sequence += 1
            msg.generation = 1; msg.sequence = self.sequence; msg.connected = True
            msg.link_verified = False; msg.mapping_verified = False
            msg.axes = list(self.command['axes']); msg.dpad = list(self.command['dpad'])
            msg.lb = self.command['lb']; msg.b = self.command['b']; msg.home = self.command['home']
            self.fixture.publish(msg)

    def set_input(self, axes=(0.,)*4, dpad=(0,)*4, lb=False, b=False, home=False):
        self.command = dict(axes=tuple(axes), dpad=tuple(dpad), lb=bool(lb), b=bool(b), home=bool(home))

    def pump(self, duration=.01):
        # Drain high-rate Jog/trajectory/200 Hz feedback together; one callback
        # per sleep can starve the feedback reader and manufacture zero motion.
        for _ in range(12):
            rclpy.spin_once(self, timeout_sec=0.)
        time.sleep(duration)

    def dwell(self, duration):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            self.pump(.002)

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            self.pump(.002)
            if predicate():
                return
        raise RuntimeError(f'timeout: {description}; backend={self.backend}; guard={self.guard}')

    def service(self, client, request, timeout=6.):
        self.wait_for(client.service_is_ready, timeout, 'service ready')
        future = client.call_async(request)
        self.wait_for(future.done, timeout, 'service response')
        return future.result()

    def call(self, name, timeout=6., expect_success=True):
        response = self.service(self.service_clients[name], Trigger.Request(), timeout)
        if bool(response.success) != expect_success:
            raise AssertionError(f'{name}: {response.success}, {response.message}')
        return response.message

    def select(self, mode, axis=None, expect_success=True):
        field = 'selected_cartesian_axis' if mode == 'cartesian_axis' else 'selected_joint'
        if axis is None:
            axis = self.backend[field]
        response = self.service(self.selection_client, SelectGamepadControl.Request(control_mode=mode, joint_index=axis))
        if bool(response.success) != expect_success:
            raise AssertionError(f'select {mode}/{axis}: {response.success}, {response.message}')
        if expect_success:
            self.wait_for(lambda: self.backend.get('control_mode') == mode and
                          self.backend.get(field) == axis and
                          self.backend.get('selection_revision') == response.revision, 2., 'selection ack snapshot')
        return response

    def neutral(self):
        self.set_input()
        self.wait_for(lambda: self.backend.get('state') in ('WAITING', 'ARMED') and
                      self.backend.get('selection_ready'), 5., 'stopped neutral selection barrier')
        self.dwell(.20)

    def select_tcp(self, profile, expect_success=True):
        result = self.service(self.tcp_client, SelectGamepadTcp.Request(name=profile.name))
        require(result.success == expect_success, result.message)
        if expect_success:
            self.wait_for(lambda: self.backend.get('active_tcp') == profile.as_dict(), 2., 'active TCP')

    def select_frame(self, frame, success=True):
        response = self.service(self.frame_client, SetBool.Request(data=frame == 'tool'))
        require(response.success == success, response.message)
        if success:
            self.wait_for(lambda: self.backend.get('reference_frame') == frame, 2., 'reference frame acknowledged')

    def activate(self, axes, dpad=(0,)*4):
        self.neutral()
        self.wait_for(lambda: self.backend.get('state') == 'ARMED' and self.backend.get('neutral_seen'),
                      3., 'backend observed neutral input before the next LB press')
        self.set_input(axes=axes, dpad=dpad, lb=True)
        self.wait_for(lambda: self.backend.get('state') == 'ACTIVE' and
                      self.guard.get('state') == 'running', 10., 'new LB motion permit')
        # Throw away queued status and startup trajectories before measuring.
        self.dwell(.16)

    def release(self):
        released = time.monotonic()
        self.set_input()
        self.wait_for(lambda: self.backend.get('state') == 'ARMED' and
                      self.guard.get('stop_confirmed') is True, 5., 'LB release measured stop')
        self.wait_for(lambda: any(t >= released and all(v == 0. for v in qd) for t, qd in self.jogs),
                      1., 'zero Jog bypasses intent filter')
        first_zero = next(t for t, qd in self.jogs if t >= released and all(v == 0. for v in qd))
        require(first_zero-released < .12, 'LB release retained a filtered velocity tail')
        for field in ('requested_joint_velocity', 'filtered_joint_velocity',
                      'requested_tcp_velocity', 'filtered_tcp_velocity'):
            if self.backend.get(field) != list(ZERO):
                raise AssertionError(f'{field} not reset by release')
        return time.monotonic()-released


def require(condition, description):
    if not condition:
        raise AssertionError(description)


def audit_mock(probe):
    response = probe.service(probe.parameters, GetParameters.Request(names=['robot_description']))
    urdf = response.values[0].string_value
    plugins = [item.text for item in ET.fromstring(urdf).findall('.//ros2_control/hardware/plugin')]
    require(plugins == ['mock_components/GenericSystem'], f'not pure mock: {plugins}')
    names = probe.get_node_names_and_namespaces()
    require(not any('agx_arm_ctrl' in name or 'driver' in name for name, ns in names),
            f'real driver discovered: {names}')
    require(probe.backend.get('mode') == 'sim' and probe.backend.get('input_source') == 'fixture',
            'backend must confirm sim and fixture')
    return RobotModel(urdf), {'hardware_plugins': plugins, 'nodes': names, 'driver_absent': True}


def start_mock(probe, logs, config=None, tcp_profiles=None):
    logs.mkdir(parents=True)
    stream = (logs/'stack.log').open('w', encoding='utf-8')
    command = [sys.executable, '/opt/ros/jazzy/bin/ros2', 'launch', 'piper_servo_tracking', 'task.launch.py',
               'mode:=sim', 'gamepad:=true', 'rviz:=false', 'gamepad_input_source:=fixture',
               f'gamepad_config:={ROOT}/scripts/tools/gamepad_control/config/config.yaml']
    if config is not None:
        command.append(f'config:={config}')
    if tcp_profiles is not None:
        command.append(f'gamepad_tcp_profiles_file:={tcp_profiles}')
    process, lifeline = start_stack(command, stream, logs)
    return process, lifeline, stream


def ready(probe):
    probe.wait_for(lambda: bool(probe.backend.get('feedback')) and probe.guard.get('state') == 'idle' and
                   probe.backend.get('servo_switched') is True and bool(probe.joints), 40., 'mock ready')
    def controller_ready():
        result = probe.service(probe.controller_list, ListControllers.Request())
        return any(item.name == 'arm_controller' and item.state == 'active' for item in result.controller)
    probe.wait_for(controller_ready, 30., 'arm_controller active')
    probe.wait_for(probe.servo_pause.service_is_ready, 30., 'Servo pause service ready')
    probe.neutral()


def measure_direction(probe, model, name, axes, dpad, axis, sign, single=False):
    probe.activate(axes, dpad)
    mode = probe.backend['control_mode']
    started = time.monotonic(); q0 = probe.joints[-1][1].copy()
    probe.dwell(.30)
    require(probe.backend.get('state') == 'ACTIVE', f'{name}: lost active session')
    samples = [qd for t, qd in probe.jogs if t >= started]
    require(len(samples) >= 10, f'{name}: too few fresh Jogs')
    q1 = probe.joints[-1][1].copy()
    jog = np.median(samples, axis=0)
    trajectories = [msg for t, msg in probe.trajectories if t >= started]
    require(trajectories, f'{name}: no fresh Servo trajectory')
    if single:
        require(sign*jog[axis] > .001, f'{name}: wrong selected Jog sign {jog}')
        ignored = [i for i in range(6) if i != axis]
        require(all(qd[i] == 0. for qd in samples for i in ignored), f'{name}: another Jog axis nonzero')
        require(sign*(q1-q0)[axis] > .0002, f'{name}: mock joint did not move in requested direction {q1-q0}')
        span = np.max(np.abs([q-q0 for t, q in probe.joints if t >= started]), axis=0)
        require(np.max(span[ignored]) < 2e-4, f'{name}: nonselected mock feedback drift {span}')
        for msg in trajectories:
            indices = [msg.joint_names.index(JOINTS[i]) for i in ignored]
            for point in msg.points:
                require(all(abs(point.positions[index]-q0[i]) < 2e-4 for i, index in zip(ignored, indices)),
                        f'{name}: nonselected Servo positions retained a previous command')
                if point.velocities:
                    require(all(abs(point.velocities[index]) < 1e-7 for index in indices),
                            f'{name}: nonselected Servo velocity retained a previous command')
        displacement = (q1-q0).tolist()
    else:
        twist = model.jacobian(q0) @ jog
        require(sign*twist[axis] > 1e-5, f'{name}: wrong Jacobian velocity sign {twist}')
        for field in ('requested_tcp_velocity', 'filtered_tcp_velocity'):
            intent = probe.backend[field]
            require(sign*intent[axis] > 0. and all(v == 0. for i, v in enumerate(intent) if i != axis),
                    f'{name}: wrong {field} {intent}')
        p0, p1 = model.pose(q0), model.pose(q1)
        delta = np.r_[p1[:3]-p0[:3],
                      (Rotation.from_quat(p1[3:])*Rotation.from_quat(p0[3:]).inv()).as_rotvec()]
        require(sign*delta[axis] > (2e-5 if axis < 3 else 1e-4), f'{name}: wrong actual FK delta {delta}')
        weights = np.array([1., 1., 1., .25, .25, .25])
        require(sign*(weights*twist)[axis]/np.linalg.norm(weights*twist) > .95,
                f'{name}: solved velocity is not aligned with requested TCP axis {twist}')
        require(sign*(weights*delta)[axis]/np.linalg.norm(weights*delta) > .95,
                f'{name}: actual FK delta is not aligned with requested TCP axis {delta}')
        displacement = delta.tolist()
    stop_time = probe.release()
    print(f'PASS {name}', flush=True)
    result = {'mode': mode, 'direction': name, 'jog_samples': len(samples), 'median_jog_rad_s': jog.tolist(),
              'measured_delta': displacement, 'servo_samples': len(trajectories), 'release_stop_s': stop_time}
    return result


def navigation_and_switching(probe):
    probe.neutral(); probe.select('single_axis', 1); probe.neutral()
    before = probe.backend['selection_revision']
    probe.set_input(dpad=(0, 0, 0, 1)); probe.dwell(.40)
    require(probe.backend['selected_joint'] == 2 and probe.backend['selection_revision'] == before+1,
            'held DPad must select exactly one joint')
    probe.dwell(.25)
    require(probe.backend['selected_joint'] == 2, 'held DPad repeated')
    probe.neutral(); probe.set_input(dpad=(0, 0, 0, 1)); probe.dwell(.25)
    require(probe.backend['selected_joint'] == 3, 'second DPad press did not select')
    for joint, dpad in ((6, (0, 0, 0, 1)), (1, (0, 0, 1, 0))):
        probe.neutral(); probe.select('single_axis', joint); probe.neutral()
        revision = probe.backend['selection_revision']
        probe.set_input(dpad=dpad); probe.dwell(.30)
        require(probe.backend['selected_joint'] == joint and probe.backend['selection_revision'] == revision,
                'navigation wrapped at endpoint')
    probe.neutral(); probe.select('single_axis', 1)
    probe.speed.publish(Float64(data=.25)); probe.dwell(.20)
    probe.neutral(); probe.select('cartesian', 1); probe.neutral()
    probe.speed.publish(Float64(data=.35)); probe.dwell(.20)
    probe.neutral(); probe.select('single_axis', 1)
    require(probe.backend['speed_scale'] == .35, 'joint mode lost shared speed')
    probe.activate((0., -.65, 0., 0.))
    revision = probe.backend['selection_revision']
    probe.select('cartesian', 1, expect_success=False)
    probe.set_input(axes=(0., -.65, 0., 0.), dpad=(0, 0, 0, 1), lb=True); probe.dwell(.20)
    require(probe.backend['selection_revision'] == revision and probe.backend['selected_joint'] == 1,
            'active selection or navigation changed the joint')
    probe.release(); probe.neutral(); probe.select('cartesian', 1)
    require(probe.backend['speed_scale'] == .35, 'Cartesian speed was not remembered')
    quiet = time.monotonic(); q0 = probe.joints[-1][1].copy(); probe.dwell(.35)
    require(all(all(v == 0. for v in qd) for t, qd in probe.jogs if t >= quiet), 'switch replayed a Jog')
    require(np.max(np.abs(probe.joints[-1][1]-q0)) < 2e-4, 'switch moved mock without a new LB')
    probe.neutral(); probe.select('cartesian_axis')
    axis_field = 'selected_cartesian_axis'
    require(probe.backend[axis_field] == 1 and probe.backend['speed_scale'] == .35,
            'Cartesian single-axis must initially select X at shared speed')
    for axis, dpad in ((2, (0, 0, 0, 1)), (5, (0, 1, 0, 0))):
        probe.neutral()
        revision = probe.backend['selection_revision']
        probe.set_input(dpad=dpad); probe.dwell(.40)
        require(probe.backend[axis_field] == axis and probe.backend['selection_revision'] == revision+1,
                f'Cartesian single-axis DPad did not select and hold {CARTESIAN_AXES[axis-1]}')
    probe.neutral(); probe.speed.publish(Float64(data=.15)); probe.dwell(.20)
    probe.activate((0., -.65, 0., 0.))
    revision = probe.backend['selection_revision']
    probe.select('single_axis', 1, expect_success=False)
    probe.set_input(axes=(.55, -.65, -.75, .55), dpad=(0, 0, 0, 1), lb=True); probe.dwell(.20)
    twist = probe.backend['requested_tcp_velocity']
    require(probe.backend[axis_field] == 5 and probe.backend['selection_revision'] == revision
            and twist[4] > 0 and sum(v != 0. for v in twist) == 1, 'held LB or other controls changed Pitch jog')
    probe.set_input(axes=(.55, 0., -.75, .55), dpad=(0, 0, 0, 1), lb=True)
    probe.wait_for(lambda: probe.backend.get('requested_tcp_velocity') == list(ZERO), .20,
                   'centered vertical stick clears motion intent while holding LB')
    probe.wait_for(lambda: probe.jog == ZERO, 1.6, 'centered input reaches a zero Jog')
    braked = time.monotonic()
    probe.dwell(.20)
    require(probe.backend['state'] == 'ACTIVE' and probe.backend['filtered_tcp_velocity'] == list(ZERO)
            and all(qd == ZERO for t, qd in probe.jogs if t >= braked),
            'stick center retained velocity or canceled LB permit')
    probe.release()
    for mode in CONTROL_MODES:
        probe.neutral(); probe.select(mode)
        require(probe.backend['speed_scale'] == .15, f'{mode} lost shared speed')
        require(probe.backend[axis_field] == 5 and probe.backend['selected_joint'] == 1,
                'switching modes lost one of the selections')
    probe.speed.publish(Float64(data=.20)); probe.dwell(.20)
    return {'navigation_edges': True, 'no_wrap': True, 'active_selection_rejected': True,
            'shared_speed': True, 'switch_quiet_feedback': True,
            'cartesian_axis_memory': True, 'cartesian_axis_centered_zero': True}


def lock_and_dropout(probe, mode):
    probe.neutral(); probe.select(mode, 1)
    probe.activate((0., -.65, 0., 0.))
    probe.set_input(b=True)
    probe.wait_for(lambda: probe.backend.get('state') == 'ARMED' and probe.guard.get('stop_confirmed'), 5., 'B stops')
    revision = probe.backend['selection_revision']
    probe.select('cartesian' if mode == 'single_axis' else 'single_axis', 1, expect_success=False)
    require(probe.backend['selection_revision'] == revision, 'mode selection unlocked B')
    probe.set_input(lb=True); probe.dwell(.25)
    require(probe.backend['state'] == 'ARMED' and not probe.backend['neutral_seen'], 'held LB restarted after B')
    probe.set_input(); probe.dwell(.25)
    require(probe.backend['state'] == 'ARMED', 'recover must require a new LB')
    probe.activate((0., -.65, 0., 0.))
    probe.publish_fixture = False
    probe.wait_for(lambda: probe.backend.get('state') == 'LOCKED' and probe.guard.get('stop_confirmed'),
                   5., 'input loss locks and confirms stop')
    probe.publish_fixture = True; probe.set_input(); probe.dwell(.30)
    require(probe.backend['state'] == 'LOCKED', 'reconnection unlocked automatically')
    probe.call('recover'); probe.dwell(.25)
    return {'mode': mode, 'B_stopped_without_recovery': True, 'selection_cannot_unlock': True,
            'dropout_stopped': True, 'reconnection_stays_locked': True, 'recover_requires_new_LB': True}


def boundary_case(probe):
    probe.neutral(); probe.select('single_axis', 1)
    initial = probe.joints[-1][1].copy()
    probe.activate((0., -1., 0., 0.)); probe.dwell(.35)
    require(probe.backend['state'] == 'ACTIVE', 'outward bound request locked session')
    require(probe.backend['joint_bound_limited'], 'outward request was not limited')
    require(np.max(np.abs(probe.joints[-1][1]-initial)) < .001, 'outward request crossed configured soft margin')
    outward_scale = probe.backend['bound_velocity_scale']
    # Reverse while keeping LB held: no recovery or new session is allowed here.
    start = time.monotonic(); probe.set_input(axes=(0., 1., 0., 0.), lb=True); probe.dwell(.55)
    require(probe.backend['state'] == 'ACTIVE', 'reverse lost active session')
    require(probe.joints[-1][1][0] < initial[0]-.003, 'inward request did not retreat')
    require(any(t >= start and qd[0] < -.001 for t, qd in probe.jogs), 'no inward Jog after boundary')
    probe.set_input(b=True)
    probe.wait_for(lambda: probe.backend.get('state') == 'ARMED' and probe.guard.get('stop_confirmed'), 5., 'B after bound')
    return {'outward_limited_session_active': True, 'outward_scale': outward_scale,
            'reverse_without_recovery': True, 'B_still_stops': True,
            'initial_joints_rad': initial.tolist(), 'final_joints_rad': probe.joints[-1][1].tolist()}


def j6_approach_case(probe, model):
    probe.neutral(); probe.select('single_axis', 6)
    probe.speed.publish(Float64(data=.63))
    probe.wait_for(lambda: probe.backend.get('speed_scale') == .63, 2., 'J6 speed set')
    probe.activate((0., 1., 0., 0.))
    started = time.monotonic()
    low = model.lower[5]
    probe.wait_for(lambda: probe.joints[-1][1][5] - low < .025, 8., 'J6 approached lower limit')
    probe.dwell(.65)
    at_limit = probe.joints[-1][1][5]
    require(probe.backend['state'] == 'ACTIVE' and probe.backend['joint_bound_limited'],
            'J6 approach did not stay active and apply outward limiting')
    samples = [q[5] for stamp, q in probe.joints if stamp >= started]
    knots = [p.positions[msg.joint_names.index('joint6')] for stamp, msg in probe.trajectories
             if stamp >= started for p in msg.points]
    require(samples and knots and min(min(samples), min(knots)) >= low, 'J6 crossed the model limit')
    probe.set_input(axes=(0., -1., 0., 0.), lb=True)
    probe.wait_for(lambda: probe.joints[-1][1][5] > at_limit + .015, 3., 'J6 retreated in the same LB press')
    require(probe.backend['state'] == 'ACTIVE', 'J6 reverse lost active permit')
    probe.release()
    return {'speed_scale': .63, 'minimum_measured_rad': float(min(samples)),
            'minimum_servo_knot_rad': min(knots), 'retreated_without_recovery': True}


def tcp_positions(model, profile, joints):
    flange = model.transforms(joints)
    return flange[:, :3, 3] + flange[:, :3, :3] @ np.asarray(profile.position_m)


def home_near_j4(probe, model):
    probe.neutral()
    probe.select('single_axis', 4)
    probe.activate((0., 1., 0., 0.))
    probe.dwell(.35)
    at_limit = probe.joints[-1][1][3]
    require(probe.backend['joint_bound_limited'] and probe.backend['state'] == 'ACTIVE',
            'J4 outward input must be limited without losing the session')
    require(at_limit >= model.lower[3], 'J4 crossed the hard bound')
    probe.set_input(axes=(0., -.65, 0., 0.), lb=True)
    probe.wait_for(lambda: probe.joints[-1][1][3] > at_limit + .006, 3., 'J4 inward retreat')
    probe.release()
    probe.neutral()

    received = []
    watch = probe.create_subscription(String, '/piper_servo/guard/status',
                                      lambda msg: received.append((time.monotonic(), json.loads(msg.data)['state'])), 10)
    try:
        start_q = probe.joints[-1][1].copy()
        probe.set_input(lb=True, home=True)
        def reached(state):
            require(probe.backend['state'] != 'LOCKED', probe.backend.get('reason', 'home locked'))
            return any(phase == state for _, phase in received)
        probe.wait_for(lambda: reached('joint_executing'), 18., 'official home plan executing')
        probe.wait_for(lambda: reached('joint_done') or (probe.backend['state'] in ('STOPPING', 'ARMED') and
                       '已回零' in probe.backend['reason']), 50., 'home feedback settled')
        final_q = probe.joints[-1][1]
        require(np.max(np.abs(final_q)) < .01, 'home did not reach six joint zeros')
        probe.set_input()
        probe.neutral()
        return {'j4_outward_rad': float(at_limit), 'same_press_retreat': True, 'home_from_rad': start_q.tolist(),
                'home_final_rad': final_q.tolist(), 'max_guard_status_gap_s': max(np.diff([t for t, _ in received]))}
    finally:
        probe.destroy_subscription(watch)


def tcp_case(probe, model, profile):
    probe.neutral(); probe.select('cartesian_axis', 6)
    probe.select_tcp(profile)
    reading = probe.backend['feedback']
    q = np.asarray(reading['joints_rad'])
    flange_pose = model.pose(q)
    flange_rotation = Rotation.from_quat(flange_pose[3:])
    offset = flange_rotation.apply(profile.position_m)
    require(np.allclose(reading['xyz_m'], flange_pose[:3] + offset, atol=1e-9), 'custom TCP position mismatch')
    expected = flange_rotation * Rotation.from_euler('xyz', profile.rpy_deg, degrees=True)
    rendered = Rotation.from_euler('xyz', reading['rpy_rad'])
    require((rendered * expected.inv()).magnitude() < 1e-9, 'custom TCP rotation mismatch')

    probe.activate((0., -.80, 0., 0.))
    probe.select_tcp(FLANGE_TCP, expect_success=False)
    probe.dwell(.65)
    require(probe.backend['state'] == 'ACTIVE', 'custom TCP rotation lost active permit')
    rotated = Rotation.from_quat(model.pose(probe.joints[-1][1])[3:]) * flange_rotation.inv()
    require(rotated.as_rotvec()[2] > np.deg2rad(4.), 'custom TCP did not turn through the expected angle')
    probe.release()
    probe.neutral(); probe.select_tcp(FLANGE_TCP)
    return {'profile': profile.as_dict(), 'stopped_selection': True, 'blocked_during_motion': True,
            'rotation_about_custom_tcp': True, 'angle_deg': float(np.rad2deg(rotated.magnitude()))}


def frame_translation_cases(probe, model, profile):
    results = []
    for mode in ('cartesian', 'cartesian_axis'):
        for frame in ('base', 'tool'):
            for axis in range(3):
                probe.neutral()
                probe.select(mode, axis+1 if mode == 'cartesian_axis' else 1)
                probe.select_tcp(profile)
                probe.select_frame(frame)
                start = probe.joints[-1][1]
                p0 = tcp_positions(model, profile, start)[0]
                tool = Rotation.from_quat(model.pose(start)[3:]) * Rotation.from_euler('xyz', profile.rpy_deg, degrees=True)
                direction = np.eye(3)[axis] if frame == 'base' else tool.as_matrix()[:, axis]
                axes = [0.]*4
                axes[1 if mode == 'cartesian_axis' else (1, 0, 3)[axis]] = -.8
                started = time.monotonic()
                def along():
                    return np.dot(tcp_positions(model, profile, probe.joints[-1][1])[0] - p0, direction)
                probe.activate(axes)
                probe.wait_for(lambda: along() > .004, 4., '4 mm in selected frame')
                reached = along()
                probe.set_input(axes=tuple(-v for v in axes), lb=True)
                probe.wait_for(lambda: along() < .001, 4., 'reverse projected translation')
                probe.release()
                q = np.array([q for t, q in probe.joints if t >= started])
                delta = tcp_positions(model, profile, q) - p0
                transverse = np.max(np.linalg.norm(delta - np.outer(delta @ direction, direction), axis=1))
                final = Rotation.from_matrix(model.transforms(q)[:, :3, :3]) * Rotation.from_euler('xyz', profile.rpy_deg, degrees=True)
                error = np.rad2deg(np.max((final * tool.inv()).magnitude()))
                require(transverse < .00040 and error < .4, f'{mode} {frame} {axis}: wrong translation direction or orientation')
                results.append(dict(mode=mode, frame=frame, axis='XYZ'[axis], projected_mm=1000.*reached,
                                    cross_track_mm=1000.*transverse, orientation_deg=error))
    probe.neutral()
    probe.select_frame('base')
    probe.select_tcp(FLANGE_TCP)
    return results


def calibration_return_case(probe, model):
    probe.neutral()
    probe.select('single_axis', 1)
    reference = probe.joints[-1][1].copy()
    probe.activate((0., -.80, 0., 0.))
    probe.dwell(.55)
    probe.release()
    probe.neutral()
    displaced = probe.joints[-1][1].copy()
    require(np.max(np.abs(displaced-reference)) >= .02, 'fixture must leave its saved reference')
    require(probe.backend['state'] == 'ARMED', 'standby before point return')

    client = probe.create_client(GamepadCalibrationReturn, '/piper_servo/gamepad/calibration_return')
    publisher = probe.create_publisher(UInt64, '/piper_servo/gamepad/calibration_return_heartbeat', 1)
    request = GamepadCalibrationReturn.Request(request_id=3289, joints=reference.tolist())
    response = probe.service(client, request)
    require(response.success, response.message)
    probe.dwell(.15)
    require(probe.backend['state'] == 'ARMED', 'return started before the window was confirmed')
    require(np.max(np.abs(probe.joints[-1][1]-displaced)) < .001, 'staging moved the arm')
    started = time.monotonic()
    heartbeat_id = request.request_id
    timer = probe.create_timer(.1, lambda: publisher.publish(UInt64(data=heartbeat_id)))
    try:
        probe.wait_for(lambda: probe.backend.get('calibration_return', {}).get('state') in ('done', 'stopped'),
                       40., 'click-initiated return completed')
        status = probe.backend['calibration_return']
        require(status['state'] == 'done', status['message'])
        probe.neutral()
        require(probe.backend['state'] == 'ARMED', 'return enabled hand-control mode')
        settled = probe.joints[-1][1].copy()
        joint_error = float(np.rad2deg(np.max(np.abs(settled-reference))))
        flange_error = float(np.linalg.norm(model.pose(settled)[:3]-model.pose(reference)[:3])*1000.)
        require(joint_error <= .10, f'saved reference error {joint_error}°')
        require(not any(status['input_lb'] or status['input_home'] for stamp, status in probe.statuses
                        if stamp >= started), 'click return relied on a gamepad motion gesture')

        heartbeat_id += 1
        response = probe.service(client, GamepadCalibrationReturn.Request(
            request_id=heartbeat_id, joints=displaced.tolist()))
        require(response.success, response.message)
        probe.wait_for(lambda: probe.guard.get('state') == 'joint_executing' and
                       probe.guard.get('target_revision') == heartbeat_id, 15., 'second return in motion')
        timer.cancel()
        probe.wait_for(lambda: probe.backend.get('calibration_return', {}).get('state') == 'stopped' and
                       probe.guard.get('stop_confirmed'), 5., 'calibration window loss stops the return')
        require(np.max(np.abs(probe.joints[-1][1]-displaced)) > .01, 'abandoned return reached its target')
        return {'request_id': request.request_id, 'joint_error_deg': joint_error,
                'position_error_mm': flange_error, 'click_return': True, 'return_from_standby': True,
                'window_loss_stops_motion': True,
                'reference_rad': reference.tolist(), 'displaced_rad': displaced.tolist()}
    finally:
        probe.destroy_timer(timer)
        probe.destroy_publisher(publisher)
        probe.destroy_client(client)


def inject_mock_feedback_faults(probe, model):
    # The caller has already audited GenericSystem and an isolated fixture domain.
    require(probe.backend['mode'] == 'sim' and probe.backend['input_source'] == 'fixture', 'mock only')
    probe.neutral()
    probe.select('cartesian_axis', 6)
    probe.select_tcp(FLANGE_TCP)
    probe.select_frame('base')
    # Suppress only the mock joint-state broadcaster; keep the joystick and GUI alive.
    switch = probe.create_client(SwitchController, '/piper_servo/controller_manager/switch_controller')
    probe.activate((0.,)*4)
    try:
        def broadcaster(enable):
            request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
            if enable:
                request.activate_controllers = ['joint_state_broadcaster']
            else:
                request.deactivate_controllers = ['joint_state_broadcaster']
            request.timeout.sec = 2
            require(probe.service(switch, request).ok, 'switch mock joint_state_broadcaster')
        broadcaster(False)
        try:
            probe.wait_for(lambda: probe.backend['state'] in ('STOPPING', 'LOCKED', 'STOP_UNKNOWN') and
                           '反馈' in (probe.backend['reason'] + probe.guard.get('reason', '')),
                           3., 'fresh input with missing joint feedback')
            dropout = probe.backend['reason']
            require(probe.guard['gate_closed'], 'guard gate stayed open without feedback')
        finally:
            broadcaster(True)
        probe.set_input()
        probe.wait_for(lambda: probe.guard.get('stop_confirmed') and probe.backend['state'] == 'LOCKED',
                       5., 'feedback restoration confirms stop without restarting')
        probe.dwell(1.1)
    finally:
        probe.destroy_client(switch)
    return dict(feedback_dropout=dropout)


def run_stack(logs, summary, callback, config=None, tcp_profiles=None):
    probe = Probe(); process = lifeline = stream = None
    try:
        probe.dwell(1.)
        require(not any(ns == '/piper_servo' for name, ns in probe.get_node_names_and_namespaces()),
                'domain already contains /piper_servo; refusing to launch')
        process, lifeline, stream = start_mock(probe, logs, config, tcp_profiles)
        ready(probe); model, audit = audit_mock(probe); summary['mock_audit'] = audit
        callback(probe, model)
    finally:
        probe.destroy_node()
        if process is not None:
            summary['cleanup'] = stop_stack(process, lifeline, logs)
        if stream is not None:
            stream.close()
    summary['jog_traces'] = check_jog_traces(logs)


def check_jog_traces(logs):
    files = sorted(logs.glob('jog_event_*.json'))
    require(files, 'incident recordings missing')
    require('诊断记录写入失败' not in (logs/'stack.log').read_text(), 'failed to serialize a diagnostic event')
    durations, intervals, windows = [], [], []
    signals = []
    for path in files:
        data = json.loads(path.read_text())
        signals.extend(e['details']['signal'] for e in data['events']
                       if isinstance(e['details'], dict) and e['details'].get('signal'))
        samples = data['samples']
        windows.append(samples[-1]['monotonic_s'] - samples[0]['monotonic_s'])
        for sample in samples:
            durations.append(sample['control_cycle_s']*1000.)
            if sample['tick_interval_s'] is not None:
                intervals.append(sample['tick_interval_s']*1000.)
    require(max(windows) > 2.9, 'no complete diagnostic window')
    require(signals, 'backend failed to flush on stack exit')
    result = dict(files=len(files), longest_window_s=max(windows), exit_signal=signals[-1])
    if durations:
        result.update(cycle_p95_ms=float(np.percentile(durations, 95)),
                      interval_p95_ms=float(np.percentile(intervals, 95)), max_ms=max(durations))
    return result


def rotation_request(mode, axis, sign):
    if mode == 'cartesian_axis':
        return (0., -float(sign), 0., 0.), (0,)*4
    if axis == 2:
        return (0., 0., -float(sign), 0.), (0,)*4
    dpad = [0]*4
    dpad[(2 if axis == 0 else 0) + int(sign < 0)] = 1
    return (0.,)*4, tuple(dpad)


def window_shutdown_case(probe):
    probe.activate((0.,)*4)
    probe.call('shutdown')
    probe.wait_for(lambda: probe.guard.get('stop_confirmed') and probe.backend['state'] == 'LOCKED',
                   5., 'window shutdown confirms measured stop')
    require('退出' in probe.backend['reason'], 'shutdown was reported as a controller fault')
    return probe.backend['reason']


def recorded_z_lift(probe, model, mode, up):
    probe.neutral()
    probe.select(mode, 3)
    probe.select_tcp(FLANGE_TCP)
    probe.select_frame('base')
    require(probe.backend['speed_scale'] == .20, 'expected the recorded 20% override')
    q0 = probe.joints[-1][1]
    nominal = np.deg2rad(RECORDED_LIFT_DEG)
    np.testing.assert_allclose(q0, simulated_joints(nominal, simulation_joint6_offset('piper_l')), atol=1e-7)
    start = model.transforms(q0)[0]
    np.testing.assert_allclose(start, RobotModel(URDF.read_text(), tip='link6').transforms(nominal)[0], atol=1e-7)
    down = (0., 1., 0., 0.) if mode == 'cartesian_axis' else (0., 0., 0., 1.)
    probe.activate(down)
    if model.lower[1] < -.01 and model.upper[2] > .01:
        probe.wait_for(lambda: model.pose(probe.joints[-1][1])[2] < start[2,3]-.0002,
                       2., 'Z− inside current J2/J3 limits')
        model.check_joints(probe.joints[-1][1])
    else:
        probe.wait_for(lambda: probe.backend['cartesian_direction_blocked'], 2., 'Z− at the initial J2/J3 margin')
        require(np.max(np.abs(probe.joints[-1][1] - q0)) < 1e-5, 'outward Z− moved through the margin')
    permit = probe.guard['epoch']
    since = time.monotonic()
    probe.set_input(axes=up, lb=True)
    def height():
        return model.pose(probe.joints[-1][1])[2] - start[2, 3]
    probe.wait_for(lambda: height() >= .045, 3., f'{mode} Z+ from the recorded wrist singularity')
    upward_time = time.monotonic() - since
    rise = height()
    probe.set_input(axes=down, lb=True)
    probe.wait_for(lambda: height() <= rise - .020, 3., 'Z− after gaining clearance')
    require(probe.guard['state'] == 'running' and probe.guard['epoch'] == permit, 'permit changed during reversal')
    probe.release()
    poses = model.transforms([q for t, q in probe.joints if t >= since])
    offsets = poses[:, :3, 3] - start[:3, 3]
    transverse = np.linalg.norm(offsets[:, :2], axis=1).max()
    degrees = np.rad2deg(Rotation.from_matrix(poses[:, :3, :3] @ start[:3, :3].T).magnitude()).max()
    require(transverse < .0004, f'{mode} Z lift left the vertical line by {1000.*transverse:.3f} mm')
    if up[2] == 0.:
        require(degrees < np.rad2deg(.01), f'pure translation tilted the flange by {degrees:.3f}°')
    peak = offsets[:, 2].max()
    print(f'PASS {mode} Z lift {1000.*peak:.2f} mm, cross-track {1000.*transverse:.3f} mm', flush=True)
    probe.dwell(1.1)  # Keep the post-release second of the diagnostic window.
    return dict(mode=mode, input_axes=list(up), start_joints_deg=RECORDED_LIFT_DEG,
                start_z_mm=float(1000.*start[2, 3]), seconds_to_45_mm=upward_time,
                peak_rise_mm=float(1000.*peak), downward_travel_mm=float(1000.*(peak-offsets[-1, 2])),
                max_xy_drift_mm=float(1000.*transverse), max_orientation_change_deg=float(degrees))


def recorded_acceptance(probe, model, summary, logs):
    probe.neutral()
    probe.select('cartesian', 1)
    probe.select_tcp(FLANGE_TCP)
    probe.select_frame('tool')
    probe.speed.publish(Float64(data=.67))
    probe.wait_for(lambda: probe.backend.get('speed_scale') == .67, 2., '67% speed')
    q0 = probe.joints[-1][1]
    start = model.transforms(q0)[0]
    initial = Rotation.from_matrix(start[:3, :3])
    axis = start[:3, 1]
    def angle():
        current = Rotation.from_quat(model.pose(probe.joints[-1][1])[3:])
        return float(np.rad2deg((current * initial.inv()).as_rotvec() @ axis))

    probe.activate(*rotation_request('cartesian', 1, -1))
    probe.dwell(1.)
    negative = angle()
    require(negative < -.10, f'recorded negative tool Y stalled at {negative:.4f}°')
    probe.set_input(axes=rotation_request('cartesian', 1, 1)[0], dpad=rotation_request('cartesian', 1, 1)[1], lb=True)
    probe.dwell(2.)
    positive = angle()
    require(positive > negative + .15, f'direct reversal stalled: {negative:.4f}° to {positive:.4f}°')
    probe.set_input(lb=True)
    probe.dwell(.5)
    probe.release()
    report = dict(negative_deg=negative, after_reversal_deg=positive)
    summary['recorded_turn'] = report

    # Independent three-point frame with X along base Z. Read back feedback in base coordinates.
    work = WorkFrame('测试工件', (.3, .1, .2), (.3, .1, .3), (.2, .1, .2))
    save_workframe(work, logs/'workframes.yaml')
    probe.neutral()
    probe.select('cartesian_axis', 1)
    response = probe.service(probe.work_client, SelectGamepadFrame.Request(frame='work', workframe_name=work.name))
    require(response.success, response.message)
    probe.wait_for(lambda: probe.backend.get('workframe_name') == work.name, 2., 'work axes active')
    settings = SetGamepadStep.Request(enabled=True, linear_m=.001, angular_rad=float(np.deg2rad(1.)))
    response = probe.service(probe.step_client, settings)
    require(response.success, response.message)
    origin = model.pose(probe.joints[-1][1])[:3]
    probe.activate((0., -1., 0., 0.))
    probe.wait_for(lambda: (probe.backend.get('step') or {}).get('status') == '步进完成', 6., '1 mm work +X step')
    endpoint = model.pose(probe.joints[-1][1])[:3]
    probe.dwell(.5)
    drift = float(np.linalg.norm(model.pose(probe.joints[-1][1])[:3] - endpoint))
    delta = endpoint - origin
    require(abs(delta[2]-.001) <= .00005 and np.linalg.norm(delta[:2]) < .0001 and drift < .00004,
            f'wrong direction, step distance or autorepeat: {delta}, {drift}')
    summary['work_step'] = dict(xyz_change_mm=(1000*delta).tolist(), held_drift_mm=1000*drift)
    probe.release()
    probe.neutral()
    probe.select('cartesian_axis', 6)
    probe.select_frame('tool')
    probe.activate((0., -1., 0., 0.))
    probe.wait_for(lambda: (probe.backend.get('step') or {}).get('status') == '步进完成', 6., 'one degree about tool axis')
    step = probe.backend['step']
    require(abs(np.rad2deg(step['progress']) - 1.) <= .04, 'angular increment completion')
    summary['tool_step_deg'] = float(np.rad2deg(step['progress']))
    probe.release()
    probe.neutral()
    summary['window_shutdown'] = window_shutdown_case(probe)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recorded', action='store_true', help='real incident pose, direct reversal, work frame and increments on mock')
    args = parser.parse_args()
    require(DOMAIN.isdigit() and 0 <= int(DOMAIN) <= 232 and DOMAIN != '43', 'use an unused non-default ROS domain')
    outputs = ROOT/'outputs/gamepad_control'
    outputs.mkdir(parents=True, exist_ok=True)
    lockfile = (outputs/f'mock_domain_{DOMAIN}.lock').open('a')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    suite = 'recorded' if args.recorded else 'three_modes'
    logs = outputs/f'{suite}_{time.strftime("%Y%m%d_%H%M%S")}_d{DOMAIN}_{os.getpid()}'
    logs.mkdir(parents=True)
    summary = {'domain': DOMAIN, 'fixture_only': True, 'real_hardware': False, 'passed': False,
               'logs': str(logs), 'directions': []}
    sources = ['tests/gamepad_sim_integration.py', 'scripts/tools/gamepad_control/core.py',
               'scripts/tools/gamepad_control/motion.py', 'scripts/tools/gamepad_control/config/config.yaml',
               'scripts/task/servo_tracking/gamepad_backend.py', 'scripts/task/servo_tracking/guard.py',
               'scripts/task/servo_tracking/task.launch.py', 'scripts/task/servo_tracking/core.py',
               'scripts/task/servo_tracking/cartesian_jog.py', 'scripts/tools/gamepad_control/jog_constraints.py',
               'scripts/task/servo_tracking/joint_qp.py', 'scripts/task/servo_tracking/joint_motion.py',
               'scripts/task/common/servo/kinematics.py', 'scripts/tools/gamepad_control/panel_link.py',
               'scripts/task/servo_tracking/jog_increment.py', 'scripts/tools/gamepad_control/workframes.py',
               'scripts/tools/gamepad_control/jog_trace.py', 'scripts/tools/gamepad_control/stack_supervisor.py']
    summary['source_sha256'] = {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}
    tcp_profiles = logs/'tcp_profiles.yaml'
    custom = TcpProfile('仿真测试工具', (.001, -.0025, .201), (5., -4., 12.))
    save_tcp_profile(custom, tcp_profiles)
    rclpy.init()
    try:
        if args.recorded:
            config = yaml.safe_load((ROOT/'scripts/task/servo_tracking/config/config.yaml').read_text())
            config.update(initial_joints=np.deg2rad(RECORDED_LIFT_DEG).tolist(),
                          control_config=str(ROOT/'scripts/task/servo_tracking/config/control.yaml'))
            lift_path = logs/'wrist_zero_task.yaml'
            lift_path.write_text(yaml.safe_dump(config))
            summary['z_lifts'] = {}
            for name, mode, axes in (('single_z', 'cartesian_axis', (.10158, -1., 0., 0.)),
                                     ('dual_z', 'cartesian', (0., 0., 0., -1.)),
                                     ('dual_z_yaw', 'cartesian', (0., 0., -.27147, -1.))):
                result = summary['z_lifts'][name] = {}
                def lift(probe, model):
                    result['motion'] = recorded_z_lift(probe, model, mode, axes)
                run_stack(logs/name, result, lift, lift_path, tcp_profiles=tcp_profiles)
            config['initial_joints'] = RECORDED_JOINTS
            path = logs/'task.yaml'
            path.write_text(yaml.safe_dump(config))
            run_stack(logs/'mock', summary, lambda probe, model: recorded_acceptance(probe, model, summary, logs),
                      path, tcp_profiles=tcp_profiles)
            summary['passed'] = True
            return
        def exercise(probe, model):
            summary['switching'] = navigation_and_switching(probe)
            summary['custom_tcp'] = tcp_case(probe, model, custom)
            summary['translation_frames'] = frame_translation_cases(probe, model, custom)
            summary['calibration_return'] = calibration_return_case(probe, model)
            for joint in range(1, 7):
                for sign in (1, -1):
                    probe.neutral(); probe.select('single_axis', joint)
                    summary['directions'].append(measure_direction(probe, model, f'J{joint}{sign:+}',
                        (0., -.65*sign, 0., 0.), (0,)*4, joint-1, sign, single=True))
            probe.neutral(); probe.select('cartesian', 1)
            cases = [('X', (0., -.65, 0., 0.), (0,)*4), ('Y', (-.65, 0., 0., 0.), (0,)*4),
                     ('Z', (0., 0., 0., -.65), (0,)*4), ('Rx', (0.,)*4, (0, 0, 1, 0)),
                     ('Ry', (0.,)*4, (1, 0, 0, 0)), ('Rz', (0., 0., -.65, 0.), (0,)*4)]
            for axis, (name, axes, dpad) in enumerate(cases):
                for sign in (1, -1):
                    opposite = tuple(reversed(dpad)) if axis in (3, 4) and sign < 0 else dpad
                    if axis == 3 and sign < 0: opposite = (0, 0, 0, 1)
                    if axis == 4 and sign < 0: opposite = (0, 1, 0, 0)
                    summary['directions'].append(measure_direction(probe, model, f'{name}{sign:+}',
                        tuple(sign*v for v in axes), opposite, axis, sign))
            for axis, name in enumerate(CARTESIAN_AXES, 1):
                for sign in (1, -1):
                    probe.neutral(); probe.select('cartesian_axis', axis)
                    summary['directions'].append(measure_direction(probe, model, f'{name} single-axis {sign:+}',
                        (0., -.65*sign, 0., 0.), (0,)*4, axis-1, sign))
            probe.neutral(); probe.select('single_axis', 2)
            summary['cartesian_to_single_axis'] = measure_direction(probe, model,
                'Cartesian-to-J2 switch', (0., -.65, 0., 0.), (0,)*4, 1, 1, single=True)
            summary['stops'] = [lock_and_dropout(probe, mode) for mode in CONTROL_MODES]
            summary['feedback_faults'] = inject_mock_feedback_faults(probe, model)
            summary['boundary_upper'] = probe.backend['joint_limits_rad']['upper'][0]
            probe.call('stop')
            probe.wait_for(lambda: probe.guard.get('stop_confirmed'), 5., 'final stop')
        run_stack(logs/'directions', summary, exercise, tcp_profiles=tcp_profiles)
        # Only this generated copy changes the mock start; user task points stay untouched.
        config = yaml.safe_load((ROOT/'scripts/task/servo_tracking/config/config.yaml').read_text())
        config['initial_joints'][0] = summary['boundary_upper']-.014
        config['initial_joints'][5] = float(np.deg2rad(-150.))
        config['control_config'] = str(ROOT/'scripts/task/servo_tracking/config/control.yaml')
        path = logs/'boundary_task.yaml'; path.write_text(yaml.safe_dump(config))
        boundary = {}; summary['boundary_run'] = boundary
        def exercise_bounds(probe, model):
            boundary['j6_approach'] = j6_approach_case(probe, model)
            boundary['result'] = boundary_case(probe)
        run_stack(logs/'boundary', boundary, exercise_bounds, path, tcp_profiles=tcp_profiles)
        # Nominal joints measured before the two real home-plan timeouts on 2026-12-02.
        config['initial_joints'] = [.03042109, 1.09915600, -.66947339, -2.20038895, .46369908, 2.26905020]
        home_path = logs/'home_task.yaml'
        home_path.write_text(yaml.safe_dump(config))
        home = {}
        summary['home_near_j4'] = home
        def exercise_home(probe, model):
            home['result'] = home_near_j4(probe, model)
        run_stack(logs/'home', home, exercise_home, home_path, tcp_profiles=tcp_profiles)
        summary['passed'] = True
    except BaseException as exc:
        summary['error'] = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        if rclpy.ok(): rclpy.shutdown()
        (logs/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        counts = {'z_lifts': len(summary.get('z_lifts', {})),
                  'turn_and_steps': all(k in summary for k in ('recorded_turn', 'work_step', 'tool_step_deg'))} if args.recorded else {
            'directions': len(summary['directions']), 'translation_frames': len(summary.get('translation_frames', []))}
        print(json.dumps({'passed': summary['passed'], 'logs': str(logs), **counts}, ensure_ascii=False), flush=True)
        lockfile.close()


if __name__ == '__main__':
    main()
