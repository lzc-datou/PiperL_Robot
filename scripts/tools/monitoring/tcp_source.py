"""Read-only gamepad TCP source. Never fall back to a different tip on timeout."""
import json
import math
import time

from scripts.tools.gamepad_control.tcp_profiles import (
    FLANGE_TCP, TcpProfile, builtin_tcp_profiles, load_tcp_profiles,
)


def resolve_profile(name, offset):
    builtin = builtin_tcp_profiles(offset)
    if name is None:
        return builtin[-1]
    for profile in builtin:
        if profile.name == name:
            return profile
    for profile in load_tcp_profiles():
        if profile.name == name:
            if name == 'flange':
                raise ValueError('TCP 档案名 flange 与法兰别名冲突，请指定内置全名或重命名档案')
            return profile
    if name == 'flange':
        return FLANGE_TCP
    raise ValueError(f'找不到 TCP 档案 {name}')


class TcpFollower:
    """Only expose fresh, unambiguous status for this arm on the current domain."""
    topic = '/piper_servo/gamepad/backend_status'
    max_age = .35

    def __init__(self, channel):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String

        self.channel = channel
        self.profile = self.stamp = self.publisher = None
        self.context = Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = self.executor = None
        try:
            self.node = rclpy.create_node('monitor_gamepad_tcp', context=self.context)
            self.node.create_subscription(String, self.topic, self.receive, 1)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
        except BaseException:
            self.close()
            raise

    def receive(self, message):
        self.profile = None
        try:
            doc = json.loads(message.data)
            if doc['mode'] != 'real' or doc['can_port'] != self.channel:
                return
            stamp = doc['published_wall_s']
            if (type(stamp) not in (float, int) or not math.isfinite(stamp)
                    or not 0 <= time.time()-stamp <= self.max_age
                    or (self.stamp is not None and stamp <= self.stamp)):
                return
            self.profile = TcpProfile(**doc['active_tcp'])
            self.stamp = stamp
            self.received = time.monotonic()
        except (ValueError, KeyError, TypeError, OverflowError):
            return

    def poll(self):
        self.executor.spin_once(timeout_sec=0.)
        endpoints = self.node.get_publishers_info_by_topic(self.topic)
        publisher = tuple(endpoints[0].endpoint_gid) if len(endpoints) == 1 else None
        # Discard the queued sample on discovery or handover. It may have been
        # sent by a publisher that has just disappeared from the ROS graph.
        if publisher is None or publisher != self.publisher:
            self.publisher = publisher
            self.profile = self.stamp = None
        if self.profile and (not 0 <= time.time()-self.stamp <= self.max_age
                             or not 0 <= time.monotonic()-self.received <= self.max_age):
            self.profile = None
        return self.profile

    def close(self):
        if self.executor:
            self.executor.shutdown()
        if self.node:
            self.node.destroy_node()
        self.context.try_shutdown()
