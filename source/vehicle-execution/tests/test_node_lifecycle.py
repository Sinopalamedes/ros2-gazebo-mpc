"""Lifecycle ownership: one registration, spin reuse, cleanup on exceptions."""
import importlib.util
from unittest.mock import Mock,patch
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires sourced ROS Jazzy environment')
class NodeLifecycleTests(unittest.TestCase):
    def test_executor_registered_once_and_removed_after_spins(self):
        from vehicle_execution.ros import lifecycle
        node=Mock();executor=Mock();prepare=Mock()
        with patch.object(lifecycle.signal,'signal'),patch.object(lifecycle.rclpy,'init'), \
             patch.object(lifecycle.rclpy,'ok',side_effect=[True,True,False]), \
             patch.object(lifecycle.rclpy,'try_shutdown') as shutdown, \
             patch.object(lifecycle,'SingleThreadedExecutor',return_value=executor), \
             patch.object(lifecycle.rclpy,'spin_once') as global_spin:
            lifecycle.run_node(lambda:node,prepare)
        executor.add_node.assert_called_once_with(node)
        self.assertEqual(executor.spin_once.call_count,2)
        global_spin.assert_not_called()
        executor.shutdown.assert_called_once();executor.remove_node.assert_called_once_with(node)
        prepare.assert_called_once_with(node);node.destroy_node.assert_called_once();shutdown.assert_called_once()

    def test_callback_error_destroys_node_and_context(self):
        from vehicle_execution.ros import lifecycle
        node=Mock();executor=Mock();executor.spin_once.side_effect=RuntimeError('callback failed')
        with patch.object(lifecycle.signal,'signal'),patch.object(lifecycle.rclpy,'init'), \
             patch.object(lifecycle.rclpy,'ok',return_value=True), \
             patch.object(lifecycle.rclpy,'try_shutdown') as shutdown, \
             patch.object(lifecycle,'SingleThreadedExecutor',return_value=executor):
            with self.assertRaisesRegex(RuntimeError,'callback failed'):lifecycle.run_node(lambda:node)
        executor.shutdown.assert_called_once();node.destroy_node.assert_called_once();shutdown.assert_called_once()

    def test_factory_error_still_shuts_context_down(self):
        from vehicle_execution.ros import lifecycle
        with patch.object(lifecycle.signal,'signal'),patch.object(lifecycle.rclpy,'init'), \
             patch.object(lifecycle.rclpy,'try_shutdown') as shutdown:
            with self.assertRaisesRegex(ValueError,'factory'):lifecycle.run_node(Mock(side_effect=ValueError('factory')))
        shutdown.assert_called_once()
