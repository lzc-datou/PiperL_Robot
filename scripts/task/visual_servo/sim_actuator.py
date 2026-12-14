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
        profile = settings(self.declare_parameter('visual_config', '').value)['sim_replay']
        self.plant = JointResponse(profile['joint_extra_ms'])
        self.out = self.create_publisher(JointState, 'commanded_joint_states', 1)
        self.create_subscription(JointState, 'sim/mock_joints', self.update, 1)
        self.previous = None

    def update(self, msg):
        if len(msg.name) != len(msg.position) or not set(JOINTS).issubset(msg.name):
            return
        index = [msg.name.index(name) for name in JOINTS]
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        q = self.plant.sample(t, [msg.position[i] for i in index])
        velocity = np.zeros(6)
        if self.previous is not None and 0 < t-self.previous[0] < .1:
            velocity = (q-self.previous[1])/(t-self.previous[0])
        self.previous = t, q
        self.out.publish(JointState(header=msg.header, name=JOINTS, position=q.tolist(),
                                    velocity=velocity.tolist()))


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
