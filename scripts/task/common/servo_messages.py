"""ROS Pose conversions for servo targets in base_link."""
from geometry_msgs.msg import Pose

from .servo.kinematics import normalized_pose


def pose_values(p):
    return normalized_pose([p.position.x, p.position.y, p.position.z,
                            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])


def pose_message(p):
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = map(float, p[:3])
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, p[3:])
    return msg
