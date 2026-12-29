"""Open-loop Gazebo basic motion checks; saves raw independent odometry."""
import argparse
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="runs/probes")
    parser.add_argument('--steering-profile', action='store_true')
    parser.add_argument('--speed', type=float, default=0.3)
    args = parser.parse_args()
    if args.steering_profile:
        from .steering_probe import run
        return run(args.output, args.speed)
    rclpy.init()
    node = Node("vehicle_motion_probe")
    publisher = node.create_publisher(Twist, "/vehicle/cmd_vel", 10)
    rows = []
    first = None
    done = False
    started_wall = time.monotonic()
    destination = Path(args.output) / uuid.uuid4().hex
    destination.mkdir(parents=True)

    def callback(message):
        nonlocal first, done
        sim = message.header.stamp.sec + message.header.stamp.nanosec*1e-9
        if first is None:
            first = sim
        elapsed = sim-first
        command = Twist()
        phase = "static"
        if 1 <= elapsed < 5:
            command.linear.x, phase = 0.5, "straight"
        elif 5 <= elapsed < 9:
            command.linear.x, command.angular.z, phase = 0.5, 0.15, "circle"
        elif elapsed >= 9:
            phase = "stop"
        pose, velocity = message.pose.pose, message.twist.twist.linear
        q = pose.orientation
        row = {"sim_time_s": sim, "elapsed_s": elapsed, "phase": phase,
               "x_m": pose.position.x, "y_m": pose.position.y,
               "yaw_rad": math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
               "speed_mps": math.hypot(velocity.x, velocity.y)}
        rows.append(row)
        with (destination / "trajectory.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row)+"\n")
        publisher.publish(command)
        done = elapsed >= 12

    subscription = node.create_subscription(Odometry, "/vehicle/ground_truth", callback, qos_profile_sensor_data)
    try:
        while not done and time.monotonic()-started_wall < 45:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        publisher.publish(Twist())
        static = [r for r in rows if r["phase"] == "static"]
        straight = [r for r in rows if 3 <= r["elapsed_s"] < 5]
        circle = [r for r in rows if 6 <= r["elapsed_s"] < 9]
        report = {"completed": done, "backend": "gazebo_odometry_publisher", "samples": len(rows),
                  "static_drift_m": math.hypot(static[-1]["x_m"]-static[0]["x_m"], static[-1]["y_m"]-static[0]["y_m"]) if static else None,
                  "straight_mean_speed_mps": sum(r["speed_mps"] for r in straight)/len(straight) if straight else None,
                  "circle_yaw_change_rad": circle[-1]["yaw_rad"]-circle[0]["yaw_rad"] if circle else None,
                  "final_speed_mps": rows[-1]["speed_mps"] if rows else None}
        (destination / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps({"directory": str(destination), "report": report}, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    if not done:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
