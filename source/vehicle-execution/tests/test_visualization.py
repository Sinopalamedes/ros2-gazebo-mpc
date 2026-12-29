import importlib.util
import math
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires sourced ROS Jazzy environment')
class VisualizationTests(unittest.TestCase):
    def test_optional_guard_status_read_failure_does_not_abort_report_save(self):
        import json
        import os
        from pathlib import Path
        import tempfile
        import time
        from types import SimpleNamespace
        from unittest.mock import patch
        from vehicle_execution.execution import Execution
        from vehicle_execution.ros.vehicle_node import VehicleNode
        original_read = Path.read_text
        for mode in ('valid', 'disappeared', 'malformed'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temporary:
                runtime = Path(temporary)
                for name in ('world.sdf', 'vehicle.urdf', 'vehicle.urdf.xacro'):
                    (runtime / name).write_text('test model', encoding='utf-8')
                (runtime / 'manifest.json').write_text('{}', encoding='utf-8')
                guard = runtime / 'actuator-guard.json'
                guard.write_text('{"expired":false}', encoding='utf-8')
                def read(path, *args, **kwargs):
                    if path == guard:
                        if mode == 'disappeared':
                            raise FileNotFoundError('simulated replacement race')
                        if mode == 'malformed':
                            return '{'
                    return original_read(path, *args, **kwargs)
                fake = SimpleNamespace(engine=Execution(), runtime_dir=runtime,
                    recorder=SimpleNamespace(directory=runtime, close=lambda _: None),
                    output=runtime, failed=False, scenario='normal', action_id=None,
                    rows=[], started_wall=time.monotonic()-1, rejected_observations=0,
                    last_observation_error=None, joint_rows=[],
                    steering_feedback=SimpleNamespace(wheelbase=1.0, track=.8, rejected=0))
                with patch.dict(os.environ, {'VEHICLE_RUNTIME_DIR': str(runtime)}), patch.object(Path, 'read_text', read):
                    VehicleNode.save(fake)
                report = json.loads((runtime / 'report.json').read_text())
                if mode == 'valid':
                    self.assertEqual(report['actuator_guard'], {'expired': False})
                    self.assertNotIn('actuator_guard_status_error', report)
                else:
                    self.assertIsNone(report['actuator_guard'])
                    self.assertEqual(report['actuator_guard_status_error'],
                                     'FileNotFoundError' if mode == 'disappeared' else 'JSONDecodeError')

    def test_observing_completed_action_keeps_feedback_fresh_without_runner_timeout(self):
        import time
        from types import SimpleNamespace
        from nav_msgs.msg import Odometry
        from vehicle_execution.ros.vehicle_node import VehicleNode
        class Broadcaster:
            def sendTransform(self, transform):
                pass
        calls = []
        fake = SimpleNamespace(tf_broadcaster=Broadcaster(), done=True,
                               stop=lambda: calls.append('stop'), last_received=0,
                               started_wall=0, last_valid_stamp_ns=None)
        message = Odometry()
        message.header.frame_id, message.child_frame_id = 'world', 'rear_axle'
        message.header.stamp.sec = 1
        message.pose.pose.orientation.w = 1.0
        VehicleNode._on_odometry(fake, message)
        self.assertLess(time.monotonic() - fake.last_received, 0.1)
        VehicleNode.watchdog(fake)
        self.assertEqual(calls, ['stop'])

    @classmethod
    def setUpClass(cls):
        import rclpy
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        import rclpy
        rclpy.try_shutdown()

    def test_reference_and_goal_share_world_endpoint(self):
        from builtin_interfaces.msg import Time
        from vehicle_execution.ros.messages import reference_message
        from vehicle_execution.observability.visualization import VisualizationNode
        path = reference_message([(0, 0), (3, 3)], Time(sec=2))
        self.assertEqual(path.header.frame_id, 'world')
        self.assertEqual(path.poses[-1].pose.position.y, 3)
        node = VisualizationNode()
        messages = []
        class Capture:
            def publish(self, message):
                messages.append(message)
        try:
            node.goal_pub = Capture()
            node.path(path)
            self.assertEqual(messages[0].pose.position.x, 3)
            self.assertEqual(messages[0].header.stamp.sec, 2)
            self.assertEqual(messages[0].header.frame_id, 'world')
        finally:
            node.destroy_node()

    def test_actual_path_only_uses_valid_measured_positions(self):
        from nav_msgs.msg import Odometry
        from vehicle_execution.observability.visualization import VisualizationNode
        node = VisualizationNode()
        try:
            message = Odometry()
            message.header.frame_id, message.child_frame_id = 'world', 'rear_axle'
            message.pose.pose.orientation.w = 1.0
            message.pose.pose.position.x = 1.25
            node.odometry(message)
            message.pose.pose.position.x = 2.5
            node.odometry(message)
            node.odometry(message)
            self.assertEqual([p.pose.position.x for p in node.actual.poses], [1.25, 2.5])
            message.header.frame_id = 'other'
            message.pose.pose.position.x = 3.5
            node.odometry(message)
            message.header.frame_id = 'world'
            message.pose.pose.position.x = math.nan
            node.odometry(message)
            self.assertEqual(len(node.actual.poses), 2)
        finally:
            node.destroy_node()
