"""RViz data from measured odometry; never uses predicted states as trajectory."""
import copy
import math
import json

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from std_msgs.msg import String
from vehicle_execution.ros.lifecycle import run_node
from vehicle_execution.ros.messages import latched_qos


class VisualizationNode(Node):
    def __init__(self):
        super().__init__('vehicle_visualization')
        self.actual = Path()
        self.actual.header.frame_id = 'world'
        self.reference = None
        self.actual_pub = self.create_publisher(Path, '/vehicle/actual_path', latched_qos())
        self.goal_pub = self.create_publisher(Marker, '/vehicle/goal_marker', latched_qos())
        self.status_pub = self.create_publisher(Marker, '/vehicle/status_marker', latched_qos())
        self.odom_sub = self.create_subscription(Odometry, '/vehicle/ground_truth', self.odometry, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/vehicle/reference_path', self.path, latched_qos())
        self.status_sub = self.create_subscription(String, '/vehicle/execution_status', self.status, latched_qos())

    def status(self, message):
        data = json.loads(message.data)
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.ns, marker.id = 'status', 1
        marker.type, marker.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = 2.0, -1.0, 1.0
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.25
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
        error = data.get('position_error_m')
        marker.text = (f"{data['state']} | {data.get('reason') or ''}\n"
                       f"speed: {data['speed_mps']:.3f} m/s | goal error: {error:.3f} m" if error is not None
                       else f"{data['state']}")
        self.status_pub.publish(marker)

    def odometry(self, message):
        if message.header.frame_id != 'world' or message.child_frame_id != 'rear_axle':
            return
        position = message.pose.pose.position
        if not all(math.isfinite(v) for v in (position.x, position.y, position.z)):
            return
        self.actual.header = copy.deepcopy(message.header)
        # Keep physically stationary samples from growing the path indefinitely.
        if not self.actual.poses or math.hypot(position.x - self.actual.poses[-1].pose.position.x,
                                              position.y - self.actual.poses[-1].pose.position.y) >= 0.01:
            pose = PoseStamped()
            pose.header = copy.deepcopy(message.header)
            pose.pose = copy.deepcopy(message.pose.pose)
            self.actual.poses.append(pose)
            self.actual.poses = self.actual.poses[-10000:]
        self.actual_pub.publish(self.actual)

    def path(self, message):
        if message.header.frame_id != 'world' or not message.poses:
            return
        self.reference = message
        marker = Marker()
        marker.header = copy.deepcopy(message.header)
        marker.ns, marker.id = 'goal', 0
        marker.type, marker.action = Marker.SPHERE, Marker.ADD
        marker.pose = copy.deepcopy(message.poses[-1].pose)
        marker.pose.position.z = 0.12
        marker.scale.x = marker.scale.y = marker.scale.z = 0.25
        marker.color.r, marker.color.g, marker.color.a = 1.0, 0.25, 1.0
        self.goal_pub.publish(marker)


def main():
    run_node(VisualizationNode)


if __name__ == '__main__':
    main()
