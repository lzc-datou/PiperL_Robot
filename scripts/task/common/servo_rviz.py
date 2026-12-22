"""RViz-only bridge for the ideal MoveJ simulation. No driver or joint command publishers."""
from collections import OrderedDict
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
import numpy as np
from piper_servo_tracking.msg import SimTrackingFrame, SimTrackingResult
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
import yaml

from .servo_messages import pose_message
from .servo.geometry import pose7
from .servo.task_priority import tool_roll
from .servo.timing import wait_until
from .sim_display import paired_robots, software_renderer, tracking_camera

NS = '/piper_servo'


def rviz_config(marker=False):
    path = Path(get_package_share_directory('piper_servo_tracking'))/'config/servo.rviz'
    display = yaml.safe_load(path.read_text())
    items = display['Visualization Manager']['Displays'][0]['Displays']
    hidden = ('/WorkspaceDisplay',) if marker else ('/InteractiveMarkers', '/WorkspaceDisplay')
    items[:] = [d for d in items if not d['Class'].endswith(hidden)]
    if marker:
        display['Panels'][0]['Name'] = '五维伺服'
    paired_robots(display)
    tracking_camera(display)
    return display


def tracking_frame(stamp, q, board, distance):
    frame = SimTrackingFrame()
    frame.header.stamp = stamp
    frame.header.frame_id = 'base_link'
    frame.feedback = q.tolist()
    frame.has_target = True
    if distance is None:
        frame.reference = SimTrackingFrame.MARKER
        frame.marker = pose_message(board)
        return frame
    frame.reference = SimTrackingFrame.BOARD
    frame.board = pose_message(pose7(board))
    frame.size_m = [.060, .060]
    frame.distance_m = distance
    return frame


def launch_rviz(output, robot, marker=False):
    config, params = output/'visual.rviz', output/'display_model.yaml'
    config.write_text(yaml.safe_dump(rviz_config(marker), allow_unicode=True))
    model = {**robot.robot_description, **robot.robot_description_semantic}
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': model}}, width=1000000))
    env = dict(os.environ, ROS_LOG_DIR=str(output/'ros'))
    if software_renderer():
        env.update(LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='3', QT_X11_NO_MITSHM='1')
    with (output/'rviz.log').open('w') as log:
        return subprocess.Popen(['rviz2', '-d', str(config), '--ros-args', '--params-file', str(params),
                                 '-r', '__ns:='+NS,
                                 '-r', '/tf:='+NS+'/tf', '-r', '/tf_static:='+NS+'/tf_static'],
                                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


class LiveView:
    """RViz consumes the latest complete pair independently of the 200 Hz solver."""

    def __init__(self):
        self.process = self.node = self.thread = self.result = None
        self.closed = threading.Event()
        self.ready = threading.Event()
        self.paused = False
        self.target_visible = True
        self.scale = 1.
        self.last_status = 0.
        self.pending = OrderedDict()
        self.shown = self.solved = 0
        self.failure = None

    def start(self, robot, output, speed, duration, hz, distance, first):
        self.latest = first
        self.duration, self.distance = duration, distance
        self.info = f'MoveJ · {hz} Hz · {speed:g} mm/s'
        self.output = output
        os.environ['ROS_LOG_DIR'] = str(output/'ros')
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = node = rclpy.create_node('ideal_movej_display', namespace=NS)
        # The existing panel addresses absolute /piper_servo names.
        # Do not attach it to another servo stack in the same ROS domain.
        deadline = time.monotonic()+.6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if (node.count_publishers('status') or node.count_publishers('sim/tracking_reference')
                or any(name in (NS+'/start', NS+'/stop', NS+'/reset') for name, _ in node.get_service_names_and_types())):
            raise RuntimeError('此 ROS 域已有伺服任务，请换用独立的 PIPERL_ROS_DOMAIN_ID')
        self.frames = node.create_publisher(SimTrackingFrame, 'sim/tracking_reference', 1)
        self.panel = node.create_publisher(String, 'status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(SimTrackingResult, 'sim/displayed_tracking', self.displayed, 1)
        node.create_subscription(Float64, 'speed_scale', self.speed, 1)
        for action in ('start', 'stop', 'reset'):
            node.create_service(Trigger, action, self.control(action))
        self.configure()
        self.process = launch_rviz(output, robot, marker=distance is None)
        node.create_timer(.012, self.publish)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()
        print('等待 RViz 显示黄色目标和原色反馈…', flush=True)
        deadline = time.monotonic()+30.
        while not self.ready.wait(.05):
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError(f"未收到 RViz 黄模解算结果，请检查 {output/'rviz.log'}")
        self.deadline = time.monotonic()
        self.previous = 0.

    def configure(self):
        """Install task-specific input on the display node before spinning."""

    def control(self, action):
        def callback(request, response):
            if self.result is None:
                self.paused = action != 'start'
                if action != 'stop':
                    self.target_visible = action == 'start'
            response.success = True
            return response
        return callback

    def speed(self, msg):
        if .1 <= msg.data <= 1.:
            self.scale = msg.data

    def displayed(self, result):
        stamp = result.header.stamp
        expected = self.pending.pop((stamp.sec, stamp.nanosec), None)
        if expected is None or not result.has_target or not np.array_equal(result.feedback, expected):
            return
        self.shown += 1
        if result.solved:
            self.solved += 1
            self.ready.set()

    def publish(self):
        # Re-stamp a stationary sample on pause and after completion so that
        # the native display's 180 ms freshness check remains meaningful.
        t, q, board = self.latest
        stamp = self.node.get_clock().now().to_msg()
        self.pending[stamp.sec, stamp.nanosec] = q
        if len(self.pending) > 32:
            self.pending.popitem(last=False)
        frame = tracking_frame(stamp, q, board, self.distance)
        frame.has_target = self.target_visible
        self.frames.publish(frame)
        now = time.monotonic()
        if now-self.last_status < .09:
            return
        self.last_status = now
        state = '暂停' if self.paused else '跟踪中'
        detail = f'{t:.2f} / {self.duration:.2f} s'
        if not self.target_visible:
            detail = '目标已清除，开启跟踪后恢复'
        if self.result:
            state = '验收通过' if self.result['meets_goal'] else '验收未通过'
            detail = f"峰值 {self.result['position_max_mm']:.3f} mm · {self.result['normal_max_deg']:.3f}°"
        status = dict(mode='sim', visual_branch='ideal_movej', sim_tracking_display=True,
                      active=not self.paused, busy=self.result is not None,
                      state=f'{state} · {self.info}', reachability=detail, feedback_accepted=True,
                      speed_scale=self.scale, singularity_level='disabled', workspace_visible=False,
                      input_detail='理想位置执行，滑块仅调整仿真时钟倍率')
        if self.distance is None:
            status.pop('visual_branch')
            status.update(position_normal=True, ideal_marker=True, reachability=self.detail,
                          roll_error_deg=float(np.rad2deg(tool_roll(board, self.fk(q)))))
        self.panel.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def spin(self):
        try:
            while not self.closed.is_set() and self.process.poll() is None:
                rclpy.spin_once(self.node, timeout_sec=.03)
        except Exception as exc:
            self.failure = exc
        finally:
            self.closed.set()

    def check(self):
        if self.closed.is_set():
            if self.failure:
                raise RuntimeError('RViz 显示通信失败') from self.failure
            if not self.ready.is_set() or self.process.poll() not in (0, None):
                raise RuntimeError(f"RViz 异常退出，请检查 {self.output/'rviz.log'}")
            raise InterruptedError('已关闭 RViz')

    def wait(self, t):
        self.deadline += (t-self.previous)/self.scale
        self.previous = t
        while self.paused and not self.closed.is_set():
            self.closed.wait(.02)
            self.deadline = time.monotonic()
        wait_until(self.deadline)
        self.check()

    def update(self, frame):
        self.latest = frame

    def finish(self, result):
        self.result = result
        print(f'RViz 同帧黄模解算成功 {self.solved}/{self.shown}，关闭 RViz 退出。', flush=True)
        self.thread.join()
        if self.failure:
            raise RuntimeError('RViz 显示通信失败') from self.failure

    def close(self):
        self.closed.set()
        if self.thread:
            self.thread.join()
        if self.process and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if self.node:
            self.node.destroy_node()
            rclpy.try_shutdown()
