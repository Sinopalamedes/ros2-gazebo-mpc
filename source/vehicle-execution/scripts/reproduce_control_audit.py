"""Current-code audit probes; historical before.json is never overwritten."""
import json
from pathlib import Path
import time
from types import SimpleNamespace

import rclpy
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from vehicle_execution.control import Config, State
from generate_test_routes import make_routes
from vehicle_execution.execution import Execution
from vehicle_execution.ros.mpc_node import MpcNode
from vehicle_execution.ros.mpc_client import MpcClient
from vehicle_execution.ros.vehicle_node import VehicleNode

results = {}
rclpy.init()
node = MpcNode()
try:
    try:
        node.receive(String(data='{broken'))
        results['malformed_json_escapes_callback'] = False
    except Exception as error:
        results['malformed_json_escapes_callback'] = type(error).__name__
finally:
    node.destroy_node()
    rclpy.try_shutdown()

engine = Execution(routes=make_routes())
engine.navigate_to('audit', engine.episode_id, 'A')
engine.controller = lambda *args: (float('nan'), 0.0, {})
row = engine.step()
results['nonfinite_controller_output_accepted'] = str(row['control']['acceleration_mps2'])
results['nonfinite_controller_rejected'] = row['diagnostic'].get('solver_status') == 'failed'

class IdleExecutor:
    def spin_once(self, timeout_sec):
        time.sleep(timeout_sec)
fake = SimpleNamespace(stamp=1, publisher=SimpleNamespace(publish=lambda msg: None),
                       executor_instance=IdleExecutor())
start = time.monotonic()
try:
    MpcClient.__call__(fake, State(), [(0, 0), (5, 0)], 0, Config())
except Exception as error:
    results['missing_result'] = dict(error=str(error), wall_wait_s=time.monotonic()-start, control_dt_s=0.1)

transforms = []
fake = SimpleNamespace(tf_broadcaster=SimpleNamespace(sendTransform=transforms.append),
                       done=False, mpc=SimpleNamespace(stamp=None), last_received=0,
                       last_control_time=1.0, engine=engine, last_valid_stamp_ns=1_000_000_000,
                       rejected_observations=0, last_observation_error=None, stop=lambda: None)
message = Odometry()
message.header.frame_id, message.child_frame_id = 'world', 'rear_axle'
message.header.stamp.nanosec = 500000000  # Earlier than last control time.
message.pose.pose.orientation.w = 1.0
VehicleNode._on_odometry(fake, message)
results['regressed_stamp'] = dict(tf_published=len(transforms), valid_receive_time_refreshed=fake.last_received > 0)

directory = Path(__file__).resolve().parents[1] / 'reports/control-iteration-20261025'
directory.mkdir(exist_ok=True)
(directory / 'after.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
print(json.dumps(results, indent=2))
