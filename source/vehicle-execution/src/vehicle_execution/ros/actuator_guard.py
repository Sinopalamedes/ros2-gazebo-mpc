"""Independent command expiry on Gazebo transport, outside observation bridge."""
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from gz.transport13 import Node as GzNode
from gz.msgs10.twist_pb2 import Twist as GzTwist

from vehicle_execution.control import Config
from vehicle_execution.ros.lifecycle import run_node


class ActuatorGuard(Node):
    # 独立执行保护进程：ROS 速度输入 → Gazebo Transport，绕开观测桥接器。
    # 指令超时后持续发送零速度；实际停稳时间仍由车辆动力学和反馈决定。
    def __init__(self):
        super().__init__('vehicle_actuator_guard')
        self.runtime = Path(os.environ['VEHICLE_RUNTIME_DIR'])
        self.config = Config(**json.loads((self.runtime/'control-config.json').read_text()))
        self.transport = GzNode()
        self.gz_publisher = self.transport.advertise('/vehicle/actuator/cmd_vel', GzTwist)
        if not self.gz_publisher:
            raise RuntimeError('Cannot advertise guarded Gazebo command topic')
        self.subscription = self.create_subscription(Twist, '/vehicle/cmd_vel', self.command, QoSProfile(depth=1))
        self.publisher = self.create_publisher(String, '/vehicle/actuator_status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timeout_s = 0.25
        self.last_command = time.monotonic()
        self.expired = False
        self.timeouts = self.invalid = self.accepted = 0
        self.timer = self.create_timer(0.05, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.forward(0, 0)

    def forward(self, speed, yaw_rate):
        message = GzTwist()
        message.linear.x, message.angular.z = float(speed), float(yaw_rate)
        if not self.gz_publisher.publish(message):
            raise RuntimeError('Gazebo command publish failed')

    def command(self, message):
        # 当前只支持前向平面运动；非法指令触发零速度，但不刷新有效指令时间。
        v, w = message.linear.x, message.angular.z
        values = (v, w, message.linear.y, message.linear.z, message.angular.x, message.angular.y)
        if (not all(math.isfinite(value) for value in values)
                or any(value != 0 for value in values[2:])
                or not 0 <= v <= self.config.max_speed + 1e-9
                or abs(w) > v*math.tan(self.config.max_steer)/self.config.wheelbase + 1e-9):
            self.invalid += 1
            self.forward(0, 0)
            return
        self.last_command = time.monotonic()
        self.expired = False
        self.accepted += 1
        self.forward(v, w)

    def watchdog(self):
        # 使用单调墙钟和独立计时器，即使观测桥或主控制停止工作也可触发。
        if time.monotonic()-self.last_command > self.timeout_s:
            if not self.expired:
                self.timeouts += 1
            self.expired = True
            self.forward(0, 0)
        self.save_status()

    def save_status(self):
        status = dict(command_timeout_s=self.timeout_s, expired=self.expired, timeouts=self.timeouts,
                      captured_monotonic_s=time.monotonic(),
                      invalid_commands=self.invalid, accepted_commands=self.accepted,
                      last_command_age_s=time.monotonic()-self.last_command)
        encoded = json.dumps(status)
        self.publisher.publish(String(data=encoded))
        temporary = self.runtime/'actuator-guard.tmp'
        temporary.write_text(encoded, encoding='utf-8')
        temporary.replace(self.runtime/'actuator-guard.json')


def main():
    run_node(ActuatorGuard, prepare_shutdown=lambda node: node.forward(0, 0))


if __name__ == '__main__':
    main()
