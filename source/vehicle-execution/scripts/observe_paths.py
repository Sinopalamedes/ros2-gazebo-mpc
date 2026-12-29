"""Verify live RViz inputs from an independently subscribing ROS node."""
import json
import math
from pathlib import Path
import time
import argparse

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import Marker
from std_msgs.msg import String
from vehicle_execution.ros.messages import latched_qos

parser = argparse.ArgumentParser()
parser.add_argument('--report-dir', default='reports/observable-mvp-20261025')
args = parser.parse_args()
rclpy.init()
node = Node('verify_observable_mvp')
received = {}
subscriptions = []
for topic, kind in [('/vehicle/reference_path', RosPath), ('/vehicle/actual_path', RosPath),
                    ('/vehicle/goal_marker', Marker), ('/vehicle/status_marker', Marker),
                    ('/vehicle/execution_status', String)]:
    subscriptions.append(node.create_subscription(kind, topic, lambda msg, key=topic: received.__setitem__(key, msg), latched_qos()))
deadline = time.monotonic() + 60
passed = False
try:
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(received) < 5:
            continue
        status = json.loads(received['/vehicle/execution_status'].data)
        if status['state'] != 'succeeded':
            continue
        reference = received['/vehicle/reference_path']
        actual = received['/vehicle/actual_path']
        goal = received['/vehicle/goal_marker']
        if not reference.poses or len(actual.poses) < 10:
            continue
        end = actual.poses[-1].pose.position
        target = reference.poses[-1].pose.position
        passed = (reference.header.frame_id == actual.header.frame_id == goal.header.frame_id == 'world'
                  and math.hypot(end.x-target.x, end.y-target.y) <= 0.21
                  and goal.pose.position.x == target.x and goal.pose.position.y == target.y
                  and status['speed_mps'] <= 0.05
                  and 'succeeded' in received['/vehicle/status_marker'].text)
        if passed:
            break
    output = dict(passed=passed, received_topics=list(received),
                  reference_points=len(received['/vehicle/reference_path'].poses) if '/vehicle/reference_path' in received else 0,
                  actual_points=len(received['/vehicle/actual_path'].poses) if '/vehicle/actual_path' in received else 0,
                  visual_confirmation='separate from live data checks')
    destination = Path(__file__).resolve().parents[1] / args.report_dir
    destination.mkdir(exist_ok=True, parents=True)
    (destination / 'live-topics.json').write_text(json.dumps(output, indent=2), encoding='utf-8')
    print(json.dumps(output))
finally:
    node.destroy_node()
    rclpy.try_shutdown()
raise SystemExit(0 if passed else 1)
