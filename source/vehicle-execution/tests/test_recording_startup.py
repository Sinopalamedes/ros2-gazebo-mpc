"""Slow journal preparation must finish before the first motion observation."""
from dataclasses import asdict
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires sourced ROS Jazzy environment')
class RecordingStartupTests(unittest.TestCase):
    def test_slow_journal_setup_preserves_observation_health_and_initial_state(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from vehicle_execution.control import Config, control
        from vehicle_execution.ros import vehicle_node
        from vehicle_execution.observability.recording import Recorder

        rclpy.init()
        node = None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                runtime = Path(temporary)
                (runtime / 'control-config.json').write_text(json.dumps(asdict(Config())))
                (runtime / 'test-routes.json').write_text(json.dumps({
                    'frame_id': 'world', 'routes': {'A': [[0, 0], [5, 0]]}}))
                (runtime / 'vehicle.urdf').write_text(
                    '<robot><gazebo><plugin name="gz::sim::systems::AckermannSteering">'
                    '<kingpin_width>0.8</kingpin_width></plugin></gazebo></robot>')
                for name in ('vehicle.urdf.xacro', 'world.sdf'):
                    (runtime / name).write_text('test asset')
                clock = [time.monotonic()]

                def slow_recorder(*args):
                    clock[0] += 2.0
                    return Recorder(*args)

                with patch.dict(os.environ, {'VEHICLE_RUNTIME_DIR': str(runtime)}), \
                     patch.object(vehicle_node, 'MpcClient', return_value=Mock(side_effect=control)), \
                     patch.object(vehicle_node, 'JointReader'), \
                     patch.object(vehicle_node, 'Recorder', side_effect=slow_recorder) as recorder, \
                     patch.object(vehicle_node.time, 'monotonic', side_effect=lambda: clock[0]):
                    node = vehicle_node.VehicleNode('A', runtime / 'runs', 'normal')
                    node.publisher = Mock()
                    message = Odometry()
                    message.header.frame_id, message.child_frame_id = 'world', 'rear_axle'
                    message.header.stamp.sec = 1
                    message.pose.pose.orientation.w = 1.0
                    message.pose.pose.position.x = 0.01
                    node.on_odometry(message)
                    node.watchdog()
                    self.assertIsNone(node.engine.actions[node.action_id]['pending'])
                    self.assertEqual(recorder.call_count, 1)
                    clock[0] += 0.1
                    node.save()
                    manifest = json.loads((node.recorder.directory / 'manifest.json').read_text())
                    self.assertEqual(manifest['initial_state']['x_m'], 0.01)
                    self.assertEqual(manifest['action_plan'], ['A'])
        finally:
            if node is not None:
                node.mpc.destroy_node()
                node.destroy_node()
            rclpy.try_shutdown()
