"""Closed-gate operations for the real visual MoveJ Guard only."""
import time
import numpy as np
from std_srvs.srv import Trigger

from scripts.tools.gamepad_control.panel_link import PanelLink


class MoveJHandover:
    def __init__(self, guard, stationary, token):
        self.guard = guard
        self.stationary = stationary
        self.panel = PanelLink(token) if token else None

    @property
    def enabling(self):
        return self.panel is not None and self.panel.action == 'enable'

    def close(self):
        if self.panel:
            self.panel.close()
            self.panel = None

    def required(self):
        return self.guard.drive_snapshot().get('ctrl_mode') == '2'

    def _ready(self, *, enabling=False):
        g = self.guard
        if (not g.closed or g.closing is not None or g.hold_pending or
                g.config['fast_mode'] or g.state not in (('idle',) if enabling else ('idle', 'takeover'))
                or (g.stop_has_been_requested and not g.stop_confirmed)):
            raise ValueError('请先停止视觉跟踪，等待关节停稳、控制门关闭')
        if g.state == 'idle' and (not g.joint.can_plan() or
                                 (g.stop_future is not None and not g.stop_future.result().success)):
            raise ValueError('等待旧动作或保持服务完成')
        g.check_sources()
        drive = g.drive_snapshot()
        if not drive or drive['err_status'] != '0' or drive['arm_status'] != '0':
            raise ValueError('六轴或机械臂诊断缺失、过期或异常')
        ctrl, teach, mode = drive['ctrl_mode'], drive['teach_status'], drive['mode_feedback']
        if not ((ctrl == '2' and teach == '2' and mode == '1') or
                (ctrl == '1' and mode == '1' and teach in ('0', '2', '6')) or
                (enabling and ctrl == '0' and teach in ('0', '2', '6') and mode in ('0', '1'))):
            raise ValueError(f'未就绪 ctrl_mode={ctrl}, teach_status={teach}, mode_feedback={mode}')
        if not enabling and not drive['enabled']:
            raise ValueError('请先在控制面板确认六轴使能')
        q = g.feedback.get(g.config['feedback_timeout'])
        g.model.check_feedback(q, zero_tolerance=g.config['zero_feedback_tolerance'])
        if not self.stationary.confirmed(time.monotonic(), g.config['feedback_timeout']):
            raise ValueError('等待实测关节连续停稳')
        return drive, q

    def start(self):
        # Only an explicit visual preparation request may reach this point.
        g = self.guard
        drive, q = self._ready()
        if drive['ctrl_mode'] != '2':
            raise ValueError('控制模式已变化，请重新开启跟踪')
        self.origin = q.copy()
        self.ack = None
        try:
            g.stop_future = g.hold.call_async(Trigger.Request())
        except RuntimeError as exc:
            raise ValueError(f'请求当前位置保持失败 {exc}') from exc
        g.epoch += 1
        self.epoch = g.epoch
        g.stage_time = time.monotonic()
        g.state, g.reason = 'takeover', '示教记录已结束，保持当前位置并等待 CAN MoveJ'
        g.get_logger().info(g.reason)

    def advance(self, now):
        g = self.guard
        if g.state != 'takeover':
            return
        try:
            if g.epoch != self.epoch or now-g.stage_time > 2.:
                raise ValueError('CAN 接管已失效或超时')
            drive, q = self._ready()
            if np.max(np.abs(q-self.origin)) > g.config['hold_joint_stability']:
                raise ValueError('接管期间实测位置变化')
            if not g.stop_future.done():
                return
            if self.ack is None:
                reply = g.stop_future.result()
                if not reply.success:
                    raise ValueError('当前位置保持失败 '+reply.message)
                self.ack = time.time()
                return
            if (drive['ctrl_mode'] != '1' or
                    min(drive['arm_stamp'], drive['motor_stamp'], g.feedback.stamp) <= self.ack):
                return
            # Re-enter the ordinary preparation path. Only the later visual
            # first-step validation can authorize opening the physical gate.
            actual = g.preparation_health()
            if not g.pause_servo.service_is_ready() or g.output.get_subscription_count() != 1:
                raise ValueError('Servo 或关节控制器未就绪')
            g.get_logger().info('已确认 CAN MoveJ 和六轴新反馈，开始视觉准备')
            g.begin_alignment(actual)
        except Exception as exc:
            g.stop(f'示教后接管中止 {exc}', fault=True)

    def panel_tick(self, now):
        panel = self.panel
        if panel is None:
            return
        try:
            action = panel.poll(now)
            if action and action != 'enable':
                panel.finish('视觉伺服仅支持协同使能')
                return
            if not self.enabling:
                return
            drive, _ = self._ready(enabling=True)
            if action:
                self.enable_epoch = self.guard.epoch
                panel.grant_enable()
            if self.guard.epoch != self.enable_epoch or now-panel.started > 2.:
                raise ValueError('使能反馈未确认，请核实机械臂状态')
            if (panel.sent_at and drive['enabled'] and
                    min(drive['arm_stamp'], drive['motor_stamp']) > panel.sent_at):
                panel.finish('视觉协同使能已确认 · 六轴反馈正常')
        except (OSError, ValueError, RuntimeError) as exc:
            panel.finish(f'视觉协同使能中止 {exc}')
