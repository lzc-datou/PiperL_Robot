"""Physical RGB-D acquisition on the official multi-point ROS graph."""

import math
import os
import sys
import termios
import time
import tty
from collections import deque
from copy import deepcopy

from sensor_msgs.msg import JointState

from scripts.task.common.robot_feedback import Feedback
from scripts.task.common.runtime import Runtime
from scripts.task.servo_tracking.core import RobotModel
from scripts.task.visual_servo.clock_health import preflight, startup_offset
from scripts.tools.handeye_calibration.quality import interpolate_transform
from scripts.tools.monitoring.jasmine_view import bgr

from .camera.configuration import prepare, real_settings, verify_mount
from .camera.device import confirm_device
from .camera.rgbd import check_pair, depth_image
from .camera.source import Source
from .motion import VisitClient, settings_for_arm
from .paths import ROOT
from .startup import aligned, require_can, set_forwarding, start
from .targets import ENDPOINT_MM, HOLD_SECONDS

# Only skew may wait at the gated, unapproved observation pose. Age alone
# is advisory once the batch has been locked, never during localization.
RGBD_RECOVERY_S = 1.0
STALE_RGBD = frozenset({'unmatched_stale_header', 'stale_kernel_timestamp', 'stale_capture'})
TRANSIENT_RGBD = frozenset({'rgbd_skew', 'rgbd_exposure_skew'})


class PhysicalClient(VisitClient):
    monitor = None
    driver_owned = False
    hold_origin = False
    allow_execution = False
    batch_authorized = False
    output_gid = None

    def feedback_identity(self):
        pubs = self.node.get_publishers_info_by_topic('/feedback/joint_states')
        if len(pubs) != 1 or (pubs[0].node_namespace, pubs[0].node_name) != ('/', 'agx_arm_ctrl_single_node'):
            raise RuntimeError('实测关节反馈源异常')
        return bytes(pubs[0].endpoint_gid)

    def check_origin(self):
        aligned(self.current().q, self.observation, self.settings['start_tolerance_rad'])

    def check_output(self):
        pubs = self.node.get_publishers_info_by_topic('/control/joint_states')
        if len(pubs) != 1 or pubs[0].node_name != 'joint_state_broadcaster':
            raise RuntimeError('非独占或未知的控制器输出')
        gid = bytes(pubs[0].endpoint_gid)
        if self.output_gid is not None and gid != self.output_gid:
            raise RuntimeError('控制器发布源变化')
        self.output_gid = gid
        aligned(self.command_feedback.get(0.1).q, self.current().q, self.settings['start_tolerance_rad'])

    def execute(self, trajectory, start, duration):
        verify = getattr(self, 'before_send', None)
        if (
            not self.allow_execution
            or not self.batch_authorized
            or not self.task_gate_closed
            or not callable(verify)
        ):
            raise RuntimeError('缺少本段授权或控制门状态不符')

        def authorize():
            verify()
            self.tick(True)
            self.check_output()
            if not self.display.get_subscription_count():
                raise RuntimeError('轨迹显示已断开，停止整批执行')
            if any(item.status in (1, 2, 3) for item in self.external_status):
                raise RuntimeError('存在其他活动轨迹')
            aligned(self.current().q, start, self.settings['start_tolerance_rad'])
            set_forwarding(self, True)
            self.check_output()
            self.hold_origin = False

        self.before_send = authorize
        try:
            super().execute(trajectory, start, duration)
        except BaseException:
            set_forwarding(self, False)
            raise
        finally:
            self.before_send = None

    def hold(self, target, seconds, point=None):
        super().hold(target, seconds, point)
        set_forwarding(self, False)

    def __init__(self, settings, baseline):
        self.baseline = baseline
        super().__init__(settings)

    def tick(self, health=False):
        self.check_robot(health)
        if self.monitor and health:
            self.monitor()

    def check_robot(self, health=True):
        """Also used while waiting for the ROS camera callbacks, without recursion."""
        super().tick(health)
        startup_offset(self.baseline)
        if self.driver_owned and health:
            if self.feedback_identity() != self.feedback_gid:
                raise RuntimeError('驱动反馈源变化')
            if not self.allow_execution and self.node.count_publishers('/control/joint_states'):
                raise RuntimeError('预览时不允许存在控制输出')
            if self.hold_origin:
                self.check_origin()


class Live:
    def __init__(self, c, settings, work, log):
        self.c, self.work, self.log = c, work, log
        self.session = log.directory.name
        self.cfg = settings['limits']
        self.previous = self.packet = self.fatal = None
        self.searching = True
        self.age_warning_since = None
        self.last_rejection = ''
        self.reject_count = 0
        self.history = deque(maxlen=160)
        self.samples = Feedback()
        self.joint_topic = '/feedback/joint_states'
        self.identity = self.owner()
        c.node.create_subscription(JointState, self.joint_topic, self.receive, 20)
        self.source = Source(c.node, settings, self.session, self.arrived, self.failure)
        self.expected = settings['snapshot']

    def owner(self):
        pubs = self.c.node.get_publishers_info_by_topic(self.joint_topic)
        if len(pubs) != 1 or (pubs[0].node_namespace, pubs[0].node_name) != ('/', 'agx_arm_ctrl_single_node'):
            raise RuntimeError('实测关节反馈源异常')
        return bytes(pubs[0].endpoint_gid)

    def receive(self, msg):
        self.samples.joint_callback(msg)
        sample = self.samples.sample
        if self.samples.error:
            self.fatal = self.samples.error
        elif sample and (not self.history or self.history[-1].stamp < sample.stamp):
            self.history.append(sample)

    def arrived(self, color, depth, pair, timing):
        self.packet = (color, depth, pair)

    def failure(self, reason, fatal=False):
        if fatal:
            self.fatal = reason
        previous = self.last_rejection
        self.last_rejection = reason
        self.packet = None
        self.reject_count += 1
        if fatal or reason != previous or self.reject_count % 30 == 0:
            self.log.event('rgbd_rejected', reason=reason, fatal=fatal, count=self.reject_count)

    def waiting_at_origin(self):
        return self.searching and self.c.task_gate_closed and self.c.hold_origin

    def check_identity(self):
        if self.fatal or self.source.blocked or self.owner() != self.identity:
            raise RuntimeError(self.fatal or '设备来源变化')
        snapshot = getattr(self.source, 'snapshot', None)
        if snapshot is not None and snapshot != self.expected:
            raise RuntimeError('D405 标定或设备参数与启动预检不符')

    def can_recover(self):
        return (
            not self.searching
            and self.c.hold_origin
            and self.c.task_gate_closed
            and not self.c.batch_authorized
        )

    def warn_age(self, reason, **details):
        # Emit one warning per stale interval, not one per control tick.
        if self.age_warning_since is None:
            self.age_warning_since = time.monotonic()
            self.log.event(
                'rgbd_age_warning',
                reason=reason,
                limit_ms=self.cfg['max_age_s'] * 1000,
                batch_authorized=self.c.batch_authorized,
                **details,
            )

    @staticmethod
    def packet_age(packet):
        stamps = [v.exposure_s for v in packet[2]]
        if len(stamps) != 2 or not all(math.isfinite(t) and t > 0 for t in stamps):
            raise RuntimeError('彩深曝光时间无效')
        now = time.time()
        if max(stamps) > now:
            raise RuntimeError('彩深曝光时间超前')
        return now - min(stamps)

    def monitor(self):
        started = None
        while True:
            self.check_identity()
            packet = self.packet
            if packet is None:
                if self.waiting_at_origin():
                    return
                reason = self.last_rejection or self.source.reason or 'no_packet'
                if not self.searching and reason in STALE_RGBD:
                    self.warn_age(reason)
                    return
                failure = '未收到有效彩深帧：' + reason
                if reason not in TRANSIENT_RGBD:
                    raise RuntimeError(failure)
            else:
                age = self.packet_age(packet)
                if age <= self.cfg['max_age_s']:
                    if not self.searching and self.age_warning_since is not None:
                        self.log.event(
                            'rgbd_age_recovered',
                            serial=packet[2][0].serial,
                            age_ms=round(age * 1000, 1),
                            duration_ms=round((time.monotonic() - self.age_warning_since) * 1000, 1),
                        )
                        self.age_warning_since = None
                    if started is not None:
                        self.log.event(
                            'rgbd_recovered',
                            serial=packet[2][0].serial,
                            age_ms=round(age * 1000, 1),
                            wait_ms=round((time.monotonic() - started) * 1000, 1),
                        )
                    return
                if not self.searching:
                    self.warn_age('stale_exposure', serial=packet[2][0].serial, age_ms=round(age * 1000, 1))
                    return
                if self.waiting_at_origin():
                    return
                raise RuntimeError(f'彩深曝光时间异常，帧龄 {age*1000:.1f} ms')
            if not self.can_recover():
                raise RuntimeError(failure)
            if started is None:
                started = time.monotonic()
                self.log.event('rgbd_wait_at_origin', reason=failure, timeout_s=RGBD_RECOVERY_S)
            time.sleep(0.01)
            self.c.check_robot()
            if not self.can_recover():
                raise RuntimeError('等待彩深恢复时控制门或授权状态发生变化')
            if time.monotonic() - started >= RGBD_RECOVERY_S:
                raise RuntimeError(f'观察位等待新鲜彩深帧超时，{failure}')

    def finish_search(self):
        self.monitor()
        # A subscription callback can replace the packet between these checks.
        packet = self.packet
        if packet is None or self.packet_age(packet) > self.cfg['max_age_s']:
            return False
        self.searching = False
        return True

    def reset(self):
        self.start = self.c.stable()
        self.after = time.time()

    def frame(self):
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            self.c.tick(True)
            if self.fatal:
                raise RuntimeError(self.fatal)
            packet = self.packet
            if packet:
                color, depth, pair = packet
                stamp = pair[0].exposure_s
                rows = list(self.history)
                earliest = min(v.exposure_s for v in pair)
                if earliest > self.after and rows and rows[-1].stamp >= stamp:
                    if time.time() - earliest > self.cfg['max_age_s'] and self.waiting_at_origin():
                        self.after = max(v.exposure_s for v in pair)
                        self.log.event('rgbd_rejected', reason='stale_camera', serial=pair[0].serial)
                        continue
                    self.monitor()
                    self.optics = self.source.optics
                    self.previous = check_pair(
                        dict(color=pair[0], depth=pair[1]),
                        self.optics,
                        self.cfg,
                        self.session,
                        time.time(),
                        self.previous,
                    )
                    index = next(i for i, r in enumerate(rows) if r.stamp >= stamp)
                    bracket = rows[max(0, index - 1) : index + 1]
                    if any(max(abs(a - b) for a, b in zip(r.q, self.start.q)) > 0.003 for r in bracket):
                        raise ValueError('采集期间机械臂未停稳')
                    pose, info = interpolate_transform(
                        [(r.stamp, self.work(r.q)) for r in bracket], stamp, self.cfg['max_feedback_gap_s']
                    )
                    self.after = max(v.exposure_s for v in pair)
                    self.c.monitor = self.monitor
                    if not getattr(self, 'searching', False):
                        self.log.event(
                            'matched', stamp=stamp, gap=info['bracket_gap_s'], base_T_work=pose.tolist()
                        )
                    return bgr(color), depth_image(depth), pair[0], pose
            time.sleep(0.004)
        reason = self.source.reason or self.last_rejection or 'no_fresh_pair_or_feedback_bracket'
        raise ValueError('6 秒内未获取停稳后的同步彩深与关节反馈：' + reason)

    def display_result(self, *args):
        from .viewer import publish

        publish(self.session, *args)


def approve_batch(c, names, serial):
    """The sole terminal authorization, after publishing the exact batch at O."""

    def check():
        if not names or not c.allow_execution or c.batch_authorized or not c.task_gate_closed:
            raise RuntimeError('整批授权状态异常')
        if not c.display.get_subscription_count() or not c.targets.get_subscription_count():
            raise RuntimeError('RViz 轨迹或目标显示已断开')
        c.tick(True)
        c.check_origin()
        c.check_output()

    check()
    print('请确认现场条件、实测筒口、手眼、急停及 RViz 全部往返轨迹和净空。勿点击 MotionPlanning Execute。')
    confirm_key(
        f'D405 {serial}，整批执行 {", ".join(names)}，共 {len(names)*2} 段，每颗保持 {HOLD_SECONDS:g} 秒后自动返回 O'
    )
    check()


def confirm_key(prompt):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        print(prompt + '，按 Y 确认，其他键取消', flush=True)
        if os.read(fd, 1) not in (b'y', b'Y'):
            raise InterruptedError('未确认')
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, old)


def physical(args, log):
    if not sys.stdin.isatty() or not os.environ.get('DISPLAY'):
        raise ValueError('请在图形桌面交互终端运行')
    if (
        90 <= int(os.environ['ROS_DOMAIN_ID']) <= 99
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
    ):
        raise ValueError('实机仅使用项目本机域，禁止仿真域')
    if preflight():
        raise ValueError('时钟预检失败')
    require_can()
    baseline = startup_offset()
    initial = prepare(
        'observe',
        handeye_dir=args.handeye_dir,
        tcp_file=args.tcp_file,
        serial=args.serial,
        scene_path=args.scene,
    )
    # Keep the checked scene immutable while visit() adds this batch's envelopes.
    scene = deepcopy(initial['scene'])
    initial['hardware_exposure_clock'] = True
    # Single ROS environment shared by D405, the official driver and RViz.
    c = PhysicalClient(settings_for_arm(), baseline)
    rt = Runtime(c, ROOT, log.directory)
    try:
        from .viewer import camera, launch

        topic = initial['limits']['camera_topic']
        camera(rt, topic)
        gui = launch(rt, topic)
        snapshot = confirm_device(initial, timeout=22)
        serial = snapshot['serial']
        print('D405', serial, '手眼', initial['handeye']['directory'], '筒口偏移', initial['tcp_offset'])
        if initial['handeye']['assumed_zero_tcp']:
            print('手眼标定未记录 TCP，按零偏移，须独立核对。')
        print(
            '场景',
            scene,
            f'一次定位，筒口距表面 {ENDPOINT_MM} mm，保持 {HOLD_SECONDS:g} 秒后回到手摆观察位 O。',
            '全部规划后只确认一次，随后自动往返' if args.execute else '只预览',
        )
        print('核对实测筒口与模型、手眼、控制权、使能、反馈、急停、时钟、停止后位移及全程净空。')
        if gui.poll() is not None:
            raise RuntimeError(f'识别窗口已退出，查看 {log.directory}/viewer.log')
        # Plan with the observation snapshot while forwarding stays closed.
        # Only mark the site and CAD as checked after the operator has reviewed RViz.
        settings = dict(initial, camera_serial=serial, preview=not args.execute)
        settings.update(endpoint_mm=ENDPOINT_MM, hold_seconds=HOLD_SECONDS, soft_buds=args.soft_buds)
        if args.soft_buds:
            print('柔性花苞实验：末端连接件可碰到本批花苞，花枝移动会使后续定位失效。', flush=True)
        settings['hardware_exposure_clock'] = True
        settings['snapshot'] = snapshot
        log.write('site.json', settings)
        startup_offset(baseline)
        from .frames import verify_tree

        c.allow_execution = args.execute
        start(rt, log, args.execute, camera_settings=settings)
        verify_tree(c, settings, log)
        verify_mount(c.urdf, RobotModel(c.urdf), [0] * 6)
        from .visit import visit

        def confirm_batch(names):
            if args.soft_buds:
                print('确认范围包含末端连接件与本批花苞的可能接触。花枝移动应停止本轮。')
            approve_batch(c, names, serial)
            verified = real_settings(initial, serial, args.tcp_file, args.scene)
            verified.update(
                preview=False,
                endpoint_mm=ENDPOINT_MM,
                hold_seconds=HOLD_SECONDS,
                hardware_exposure_clock=True,
                soft_buds=args.soft_buds,
                snapshot=snapshot,
            )
            log.write('site.json', verified)
            c.batch_authorized = True

        visit(args, c, scene, log, settings, confirm_batch=confirm_batch if args.execute else None)
    finally:
        c.batch_authorized = False
        try:
            try:
                if c.driver_owned and (c.allow_execution or c.node.context.ok()):
                    set_forwarding(c, False)
            finally:
                rt.close()
        finally:
            c.close()


def check_config(args):
    from .camera.configuration import model_for_observation

    opts = prepare(
        'observe',
        handeye_dir=args.handeye_dir,
        tcp_file=args.tcp_file,
        serial=args.serial,
        scene_path=args.scene,
    )
    model_for_observation(opts)
    scene = opts['scene']
    print('配置通过，未连接硬件。手眼', opts['handeye']['directory'], '筒口', opts['tcp_offset'])
    print('标定零偏移假设', opts['handeye']['assumed_zero_tcp'], '场景', [v['id'] for v in scene['objects']])
