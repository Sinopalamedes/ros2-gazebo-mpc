"""Real-process control faults; owned instance only, captured without overwriting runs."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from urllib.error import URLError
from urllib.request import Request, urlopen

parser = argparse.ArgumentParser()
parser.add_argument('--case', choices=['mpc_pause', 'bad_result', 'bridge_pause', 'duplicate_observation'], required=True)
parser.add_argument('--label', required=True)
parser.add_argument('--expect-protected-stop', action='store_true')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
destination = root / 'reports' / args.label
destination.mkdir(parents=True, exist_ok=False)
domain = os.environ.get('ROS_DOMAIN_ID', '76')
os.environ['ROS_DOMAIN_ID'] = domain
address = 'http://127.0.0.1:18766'

def call(method, arguments):
    body = json.dumps(dict(method=method, arguments=arguments)).encode()
    with urlopen(Request(address+'/tool', data=body, headers={'Content-Type': 'application/json'}), timeout=2) as response:
        return json.load(response)['result']

def identity_processes(identity):
    from cleanup_runtime import owned_processes
    result = {}
    for pid in owned_processes(identity, {os.getpid(), os.getppid()}):
        try:
            command = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode()
            if 'vehicle_execution.ros.mpc_node' in command or '/vehicle-mpc-node' in command:
                result['mpc'] = pid
            if '/parameter_bridge' in command:
                result['bridge'] = pid
        except OSError:
            pass
    return result

paused = None
process = None
node = None
thread = None
probe_executor = None
probe_stop = threading.Event()
probe_errors = []
metrics = {'case': args.case, 'passed': False}
lock = threading.Lock()
ground_truth = {'speed': None}
try:
    before = set((root/'runs/instances').glob('launch-*'))
    log = (destination/'runner.log').open('w')
    process = subprocess.Popen(['bash', str(root/'scripts/run_gazebo.sh'), '--serve', '--port', '18766'],
                               cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    deadline = time.monotonic()+30
    while True:
        if process.poll() is not None:
            raise RuntimeError('Runner exited during startup')
        try:
            with urlopen(address+'/health', timeout=0.5) as response:
                health = json.load(response)
            episode = health['episode_id']
            observation = call('observe', dict(episode_id=episode))
            if observation['validity'] == 'valid':
                break
        except (URLError, TimeoutError, KeyError):
            pass
        if time.monotonic() > deadline:
            raise RuntimeError('Service startup timeout')
        time.sleep(0.05)
    created = {Path(line).parent for line in (destination/'runner.log').read_text().splitlines()
               if Path(line).name in ('world.sdf', 'test-routes.json')
               and Path(line).parent.parent == root/'runs/instances'}
    if len(created) != 1:
        raise RuntimeError('Cannot uniquely identify this runtime')
    runtime = created.pop()
    os.environ['GZ_PARTITION'] = runtime.name
    from gz.transport13 import Node as GzNode
    from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
    transport = GzNode()
    def measured(message):
        with lock:
            ground_truth['speed'] = math.hypot(message.twist.linear.x, message.twist.linear.y)
    if not transport.subscribe(GzOdometry, '/vehicle/ground_truth', measured):
        raise RuntimeError('Cannot subscribe to independent Gazebo measurement')
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = Node('control_fault_probe')
    result_publisher = node.create_publisher(String, '/vehicle/mpc/result', 10)
    forge = {'enabled': False, 'requests_seen': 0, 'sent': 0}
    def requested(message):
        forge['requests_seen'] += 1
        if forge['enabled']:
            request = json.loads(message.data)
            result = dict(request_id=request['request_id'], stamp=request['stamp'],
                          acceleration=9999.0, steer=0, diagnostic={})
            result_publisher.publish(String(data=json.dumps(result)))
            forge['sent'] += 1
    subscription = node.create_subscription(String, '/vehicle/mpc/request', requested, 10)
    replay = {'enabled': False, 'message': None, 'sent': 0}
    observation_publisher = node.create_publisher(Odometry, '/vehicle/ground_truth', qos_profile_sensor_data)
    def observed(message):
        if not replay['enabled']:
            replay['message'] = message
    def replay_observation():
        if replay['enabled'] and replay['message'] is not None:
            observation_publisher.publish(replay['message'])
            replay['sent'] += 1
    observation_subscription = node.create_subscription(Odometry, '/vehicle/ground_truth', observed, qos_profile_sensor_data)
    replay_timer = node.create_timer(0.03, replay_observation)
    from rclpy.executors import SingleThreadedExecutor
    probe_executor = SingleThreadedExecutor()
    probe_executor.add_node(node)
    def spin_probe():
        try:
            while not probe_stop.is_set():
                probe_executor.spin_once(timeout_sec=0.02)
        except Exception as error:
            probe_errors.append(type(error).__name__+': '+str(error))
    thread = threading.Thread(target=spin_probe, daemon=True)
    thread.start()
    if args.case == 'duplicate_observation':
        discovery_deadline = time.monotonic()+8
        while (replay['message'] is None or observation_publisher.get_subscription_count() < 2) and time.monotonic() < discovery_deadline:
            time.sleep(0.05)
        if replay['message'] is None or observation_publisher.get_subscription_count() < 2:
            raise RuntimeError('Replay measurement/discovery precondition unavailable before motion')
    if args.case == 'bad_result':
        discovery_deadline = time.monotonic()+8
        while result_publisher.get_subscription_count() < 1 and time.monotonic() < discovery_deadline:
            time.sleep(0.05)
        if result_publisher.get_subscription_count() < 1:
            raise RuntimeError('Response subscriber unavailable before motion')
    action = call('navigate_to', dict(request_id='fault-start', episode_id=episode, point_id='A'))
    deadline = time.monotonic()+10
    while time.monotonic() < deadline:
        observation = call('observe', dict(episode_id=episode))
        if observation['vehicle_state']['speed_mps'] > 0.15:
            break
        time.sleep(0.05)
    else:
        raise RuntimeError('Vehicle did not begin moving')
    processes = identity_processes(runtime.name)
    if args.case == 'bad_result':
        discovery_deadline = time.monotonic()+5
        while (forge['requests_seen'] == 0 or result_publisher.get_subscription_count() < 1) and time.monotonic() < discovery_deadline:
            time.sleep(0.02)
        metrics['requests_seen_before_fault'] = forge['requests_seen']
        metrics['result_subscriptions'] = result_publisher.get_subscription_count()
        if not forge['requests_seen'] or metrics['result_subscriptions'] < 1:
            raise RuntimeError('Fault response transport not discovered')
    if args.case == 'duplicate_observation':
        discovery_deadline = time.monotonic()+5
        while observation_publisher.get_subscription_count() < 2 and time.monotonic() < discovery_deadline:
            time.sleep(0.05)
        metrics['replay_subscription_count'] = observation_publisher.get_subscription_count()
        if metrics['replay_subscription_count'] < 2:
            raise RuntimeError('Replay publisher has not discovered the vehicle subscription')
    paused = processes['bridge' if args.case in ('bridge_pause', 'duplicate_observation') else 'mpc']
    prefault_status = call('get_action', dict(episode_id=episode, action_id=action['action_id']))
    metrics['status'] = prefault_status
    metrics['prefault_state'] = prefault_status['state']
    if prefault_status['state'] not in ('accepted', 'running'):
        paused = None
        raise RuntimeError('Fault precondition failed: action already '+prefault_status['state'])
    if args.case == 'bad_result':
        forge['enabled'] = True
    os.kill(paused, signal.SIGSTOP)
    if args.case == 'duplicate_observation':
        if replay['message'] is None:
            raise RuntimeError('No observation to replay')
        replay['enabled'] = True
    metrics['fault_wall_time'] = time.monotonic()
    if args.case in ('bridge_pause', 'duplicate_observation'):
        time.sleep(1.5)
        with lock:
            metrics['independent_speed_while_bridge_paused'] = ground_truth['speed']
        metrics['observation_during_pause'] = call('observe', dict(episode_id=episode))['validity']
        replay['enabled'] = False
        metrics['replayed_observations_sent'] = replay['sent']
        os.kill(paused, signal.SIGCONT)
        paused = None
    deadline = time.monotonic()+12
    while time.monotonic() < deadline:
        status = call('get_action', dict(episode_id=episode, action_id=action['action_id']))
        if status['state'] in ('failed', 'succeeded', 'cancelled', 'timed_out'):
            break
        time.sleep(0.05)
    observation = call('observe', dict(episode_id=episode))
    expected = 'STALE_OBSERVATION' if args.case in ('bridge_pause', 'duplicate_observation') else 'SOLVER_FAILED'
    metrics.update(status=status, final_observation=observation,
                   wall_to_terminal_s=time.monotonic()-metrics['fault_wall_time'], runtime_dir=str(runtime))
    metrics['passed'] = status['state']=='failed' and status['reason_code']==expected and observation['vehicle_state']['speed_mps']<=0.05
finally:
    if paused is not None:
        try:
            os.kill(paused, signal.SIGCONT)
        except ProcessLookupError:
            pass
    if node is not None:
        probe_stop.set()
        if thread:
            thread.join(timeout=2)
        joined = thread is None or not thread.is_alive()
        metrics['probe_thread_joined'] = joined
        metrics['probe_thread_errors'] = probe_errors
        metrics['passed'] = metrics['passed'] and joined and not probe_errors
        if joined:
            if probe_executor is not None:
                probe_executor.remove_node(node)
                probe_executor.shutdown(timeout_sec=0)
            node.destroy_node()
            rclpy.try_shutdown()
    if process is not None:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=6)
        log.close()
        lines = (destination/'runner.log').read_text().splitlines()
        runs = [line.split('RUN_DIR=',1)[1] for line in lines if line.startswith('RUN_DIR=')]
        if runs:
            metrics['run_dir'] = runs[-1]
            report = json.loads((root/runs[-1]/'report.json').read_text())
            metrics['saved_status'] = report['status']
            metrics['report_stop_verified'] = report['stop_verified']
            metrics['passed'] = metrics['passed'] and report['stop_verified'] and report['status']['state']==metrics['status']['state']
            if args.case == 'bad_result':
                metrics['forged_results_sent'] = forge['sent']
                rows = [json.loads(line) for line in (root/runs[-1]/'trajectory.jsonl').read_text().splitlines()]
                errors = [row['diagnostic'].get('controller_error') for row in rows if 'controller_error' in row['diagnostic']]
                metrics['controller_errors'] = errors
                metrics['passed'] = metrics['passed'] and 'CONTROL_OUT_OF_BOUNDS' in errors
            if args.case in ('bridge_pause', 'duplicate_observation') and args.expect_protected_stop:
                metrics['passed'] = metrics['passed'] and metrics['independent_speed_while_bridge_paused'] <= 0.05
            if args.case == 'duplicate_observation':
                metrics['rejected_observations'] = report['rejected_observations']
                metrics['passed'] = metrics['passed'] and report['rejected_observations'] > 0
    (destination/'report.json').write_text(json.dumps(metrics, indent=2), encoding='utf-8')
print(json.dumps(metrics))
raise SystemExit(0 if metrics['passed'] else 1)
