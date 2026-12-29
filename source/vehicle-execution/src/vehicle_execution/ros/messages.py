"""共享 ROS 路径消息适配，执行节点无需导入 RViz 观察节点。"""
import copy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def latched_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def reference_message(points, stamp):
    message = Path()
    message.header.frame_id = 'world'
    message.header.stamp = stamp
    for x, y in points:
        pose = PoseStamped()
        pose.header = copy.deepcopy(message.header)
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


