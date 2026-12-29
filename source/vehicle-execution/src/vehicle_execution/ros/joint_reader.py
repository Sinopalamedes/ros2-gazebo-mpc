"""Joint feedback reception stays live while the main node waits for MPC."""
import threading

from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointReader:
    def __init__(self, callback):
        self.node = Node('vehicle_joint_reader')
        self.subscription = self.node.create_subscription(JointState, '/vehicle/joint_states', callback, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True, name='joint-feedback')
        self.thread.start()

    def run(self):
        while not self.stopped.is_set():
            self.executor.spin_once(timeout_sec=.02)

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=1)
        self.executor.remove_node(self.node)
        self.executor.shutdown(timeout_sec=1)
        self.node.destroy_node()
