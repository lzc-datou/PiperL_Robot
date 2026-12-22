"""Simulation only. The JTC mock already includes trajectory and sampling delay."""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from servo_tracking.core import JOINTS
from .geometry import settings
from .sim_replay import JointResponse


class SimActuator(Node):
    def __init__(self):
        super().__init__('sim_actuator')
        config = settings(self.declare_parameter('visual_config', '').value)
        profile = config['sim_replay']
        self.plant = JointResponse(profile['joint_extra_ms'])
        self.out = self.create_publisher(JointState, 'commanded_joint_states', 1)
        self.create_subscription(JointState, 'sim/mock_joints', self.update, 1)
        self.previous = None
        self.warmup = config.get('pose_source') in ('rgb_pnp', 'sim_current')
        self.monitor_seen = None

    def velocity_ready(self, stamp):
        # At rest MoveIt only sees a state update on the first change of
        # position or dynamics. Send measured positions immediately, then
        # introduce the optional derivative after the Servo monitor starts.
        # No motion, repeated stamps or synthetic joint perturbations.
        if not self.warmup:
            return True
        if self.monitor_seen is None:
            if self.count_publishers('servo_node/status'):
                self.monitor_seen = stamp
        elif stamp-self.monitor_seen >= .20:
            self.warmup = False
        return not self.warmup

    def update(self, msg):
        if len(msg.name) != len(msg.position) or not set(JOINTS).issubset(msg.name):
            return
        index = [msg.name.index(name) for name in JOINTS]
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        q = self.plant.sample(t, [msg.position[i] for i in index])
        velocity = []
        if self.velocity_ready(t):
            if self.previous is not None and 0 < t-self.previous[0] < .1:
                velocity = ((q-self.previous[1])/(t-self.previous[0])).tolist()
            else:
                velocity = np.zeros(6).tolist()
        self.previous = t, q
        self.out.publish(JointState(header=msg.header, name=JOINTS, position=q.tolist(),
                                    velocity=velocity))


if __name__ == '__main__':
    rclpy.init()
    node = SimActuator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
