import importlib.util
import threading
import time
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires ROS')
class JointReaderTests(unittest.TestCase):
    def test_receiver_survives_main_thread_wait_and_closes(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from vehicle_execution.ros.joint_reader import JointReader
        received=threading.Event();reader=None;publisher_node=None
        rclpy.init()
        try:
            reader=JointReader(lambda _:received.set())
            publisher_node=Node('joint_reader_test_publisher')
            publisher=publisher_node.create_publisher(JointState,'/vehicle/joint_states',10)
            deadline=time.monotonic()+4
            while not received.is_set() and time.monotonic()<deadline:
                publisher.publish(JointState())
                # No executor runs in this test's main thread.
                received.wait(.05)
            self.assertTrue(received.is_set())
            reader.close()
            self.assertFalse(reader.thread.is_alive())
            reader=None
        finally:
            if reader:reader.close()
            if publisher_node:publisher_node.destroy_node()
            rclpy.try_shutdown()
