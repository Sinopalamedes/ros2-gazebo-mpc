"""Actual ROS request/TF/result chain with controlled compute delay, no vehicle motion.

Delay is injected only by this harness around the real controller; production
nodes have no test-delay setting. A late result must not become the next command.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import threading
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'src'))
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from vehicle_execution.control import Config, State
from vehicle_execution.ros.mpc_client import MpcClient
from vehicle_execution.ros.mpc_node import MpcNode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    args = parser.parse_args()
    directory = root/'reports'/args.label
    directory.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    server = MpcNode()
    transform = TransformStamped()
    transform.header.frame_id = 'world'
    transform.child_frame_id = 'rear_axle'
    transform.header.stamp.sec = 10
    transform.transform.rotation.w = 1.0
    server.buffer.set_transform(transform, 'timing_probe')
    delay = [0.0]
    original = server.controller
    def delayed(*arguments):
        time.sleep(delay[0])
        return original(*arguments)
    server.controller = delayed
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    stopped = threading.Event()
    def spin():
        while not stopped.is_set():
            executor.spin_once(timeout_sec=.01)
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    client = None
    results = []
    try:
        client = MpcClient()
        client.stamp = 10_000_000_000
        for label, seconds, expected in [('normal',0,True),('delay20',.02,True),
                                          ('delay30',.03,True),('delay100',.1,False),('after_late',0,True)]:
            delay[0] = seconds
            try:
                acceleration, steer, diagnostic = client(State(), [[0,0],[5,0]], 0, Config())
                result = dict(case=label, injected_delay_s=seconds, accepted=True,
                              acceleration=acceleration, steer=steer, diagnostic=diagnostic)
            except ValueError as error:
                result = dict(case=label, injected_delay_s=seconds, accepted=False,
                              error=str(error), diagnostic=getattr(error,'diagnostic',{}))
            result['passed'] = result['accepted']==expected
            results.append(result)
            (directory/'results.json').write_text(json.dumps(results,indent=2))
            # Let the expired response arrive; the following call receives a new ID.
            time.sleep(.15)
        assert all(r['passed'] for r in results), results
        assert results[3]['error'] in ('MPC_TIMEOUT','MPC_COMPUTE_DEADLINE'), results[3]
        print(json.dumps(results,indent=2))
    finally:
        stopped.set()
        thread.join(timeout=2)
        if client:
            client.destroy_node()
        executor.remove_node(server)
        executor.shutdown(timeout_sec=0)
        server.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
