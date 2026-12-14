"""Explicit bench-only input. The ordinary visual backend never imports this module."""
import json
import time

from servo_tracking.node import main
from scripts.task.servo_tracking.trial_trajectory import FREEHAND, FreehandTrace, PROFILES, offset
from .backend import VisualBackend
from .geometry import Goal, pose7


class TrajectoryBackend(VisualBackend):
    trial_identity = 'bench-target'

    def __init__(self):
        super().__init__()
        self.profile = self.declare_parameter('trial_trajectory', '').value
        self.axis = self.declare_parameter('trial_axis', 'base_y').value.removeprefix('base_')
        self.trial_zero_feedforward = self.declare_parameter('trial_zero_feedforward', False).value
        delay = self.declare_parameter('trial_braking_delay', .16).value
        if self.profile not in (*PROFILES, *FREEHAND) or self.axis not in ('x', 'y', 'z') or delay not in (0., .16):
            raise ValueError('无效的确定性轨迹试验配置')
        self.trace = None
        if self.profile in FREEHAND:
            if self.mode != 'sim' or self.axis != 'y' or self.trial_zero_feedforward:
                raise ValueError('自由轨迹仅支持仿真基座 Y 正常前馈')
            self.trace = FreehandTrace(self.declare_parameter('freehand_session', '').value)
        self.duration = self.trace.duration if self.trace else 6/PROFILES[self.profile][1]
        if not self.velocity_servo:
            self.controller.linear_braking_delay_s = delay
        self.target_type = 'chessboard'
        self.origin = self.started = None
        self.last_sample = 0.
        config = self.log_dir / 'configuration.json'
        snapshot = json.loads(config.read_text())
        snapshot.update(input_source='deterministic', profile=self.profile, axis=self.axis,
                        zero_feedforward=self.trial_zero_feedforward, effective_braking_delay_s=None if self.velocity_servo else delay)
        if self.trace:
            snapshot.update(source_sha256=self.trace.digest, duration_s=self.duration)
        config.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2))
        self.create_timer(1/30, self.sample)

    def subscribe_source(self):
        self.topic = 'internal/base_link/trial'

    def visual_status(self):
        status = super().visual_status()
        status['state'] = f'轨迹试验 {self.profile} · 基座 {self.axis.upper()} · ' + status['state']
        return status

    def select_visual_target(self, request, response):
        response.success, response.message = False, '确定性轨迹试验使用独占输入'
        return response

    def check_source(self):
        # Preserve the real feedback publisher identity check used in the camera path.
        self.source_ok = True
        if self.mode == 'real':
            peers = self.get_publishers_info_by_topic('/piper_servo/feedback/joint_states')
            self.source_ok = len(peers) == 1 and peers[0].node_name == 'agx_arm_ctrl_single_node'
        if not self.source_ok and self.active:
            self.stop_tracking('实机反馈来源异常')

    def start(self, request, response):
        if not self.active:
            self.origin = self.started = None
            self.last_sample = 0.
        return super().start(request, response)

    def sample(self):
        if not self.active or not self.source_ok or not self.inputs.feedback:
            return
        feedback_stamp, measured = self.inputs.feedback[-1]
        stamp = self.clock_s()
        if not 0 <= stamp-feedback_stamp <= self.visual['max_feedback_gap_s']:
            return
        if stamp <= max(self.start_after, self.last_sample):
            return
        self.check_previous_observation()
        if not self.active:
            return
        self.last_sample = stamp
        if self.origin is None:
            self.origin = measured.copy()
        if self.started is None and self.guard_state == 'running':
            self.started = stamp
            self.log.write(json.dumps(dict(event='trial_start', stamp=stamp, origin=pose7(self.origin).tolist(),
                                           axis=self.axis, profile=self.profile))+'\n')
        elapsed = stamp-self.started if self.started is not None else 0.
        if elapsed >= self.duration:
            self.log.write(json.dumps(dict(event='trial_end', stamp=stamp))+'\n')
            self.stop_tracking('确定性轨迹结束')
            return
        pose = pose7(self.origin)
        pose['xyz'.index(self.axis)] += self.trace.offset(elapsed) if self.trace else offset(self.profile, elapsed)
        center = pose[:3]+self.visual['distance_m']*self.origin[:3, 2]
        camera = measured @ self.geometry.ec
        camera_center = camera[:3, :3].T @ (center-camera[:3, 3])
        goal = Goal(pose, center, camera_center, None, None, False, False, None)
        self.accept_observation(stamp, time.monotonic(), measured, stamp-feedback_stamp, goal, goal)


if __name__ == '__main__':
    main(TrajectoryBackend)
