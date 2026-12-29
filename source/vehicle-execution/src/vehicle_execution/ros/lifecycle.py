"""Do not tear ROS context down asynchronously inside publishing callbacks."""
import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run_node(factory, prepare_shutdown=None):
    requested = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: requested.set())
    signal.signal(signal.SIGTERM, lambda *_: requested.set())
    node = None
    executor = None
    try:
        node = factory()
        # Keep registration and its wait set stable throughout the node lifetime.
        # rclpy.spin_once(node) adds/removes the node on every call otherwise.
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not requested.is_set():
            executor.spin_once(timeout_sec=0.05)
    finally:
        try:
            if executor is not None:
                executor.shutdown()
                if node is not None:
                    executor.remove_node(node)
            if node is not None:
                try:
                    if prepare_shutdown is not None:
                        prepare_shutdown(node)
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
