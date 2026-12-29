"""Persist current owned LaserScan evidence for the task supervisor."""
import json
import os
from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

from vehicle_execution.observability.lidar_observation import summarize_scan
from vehicle_execution.ros.lifecycle import run_node


class LidarNode(Node):
    def __init__(self):
        super().__init__('vehicle_lidar_observation')
        self.output=Path(os.environ['VEHICLE_RUNTIME_DIR'])/'lidar-observation.json'
        self.launch_id=os.environ['VEHICLE_LAUNCH_ID']
        self.broadcaster=StaticTransformBroadcaster(self)
        fixed=TransformStamped()
        fixed.header.stamp=self.get_clock().now().to_msg()
        fixed.header.frame_id='chassis'
        fixed.child_frame_id='limo_lidar'
        fixed.transform.translation.x=.1
        fixed.transform.translation.z=.3
        fixed.transform.rotation.w=1.
        self.broadcaster.sendTransform(fixed)
        self.subscription=self.create_subscription(LaserScan,'/vehicle/scan',self.scan,qos_profile_sensor_data)

    def scan(self,message):
        if message.header.frame_id!='limo_lidar':
            return
        try:
            value=summarize_scan(message.ranges,message.angle_min,message.angle_increment,
                                 message.range_min,message.range_max)
        except ValueError:
            return
        value.update(schema_version='vehicle-lidar-0.1',source='Gazebo gpu_lidar /vehicle/scan',
                     launch_id=self.launch_id,frame_id=message.header.frame_id,
                     sim_time_s=message.header.stamp.sec+message.header.stamp.nanosec*1e-9,
                     received_monotonic_s=time.monotonic())
        temporary=self.output.with_suffix('.tmp')
        temporary.write_text(json.dumps(value,allow_nan=False),encoding='utf-8')
        temporary.replace(self.output)


if __name__=='__main__':
    run_node(LidarNode)
