"""Run under the sourced ROS environment; portable suite reports explicit skips."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from route_fixtures import make_routes

ROS_AVAILABLE = importlib.util.find_spec('rclpy') is not None


@unittest.skipUnless(ROS_AVAILABLE, 'Requires sourced ROS Jazzy environment')
class RosArchitectureTests(unittest.TestCase):
    def test_transport_ready_probe_has_no_control_and_requires_error_ack(self):
        from types import SimpleNamespace
        from vehicle_execution.ros.mpc_client import MpcClient
        captured=[];fake=SimpleNamespace(result=None)
        def publish(message):
            request=json.loads(message.data);captured.append(request)
            fake.result=dict(request_id=request['request_id'],error='MPC_INVALID_REQUEST',stamp=None)
        fake.publisher=SimpleNamespace(publish=publish)
        fake.executor_instance=SimpleNamespace(spin_once=lambda **kw:None)
        MpcClient._wait_transport_ready(fake,time.monotonic()+1)
        self.assertEqual(set(captured[0]),{'request_id'})
        self.assertIsNone(fake.waiting);self.assertIsNone(fake.result)

    def test_transport_ready_never_accepts_a_control_as_ack(self):
        from types import SimpleNamespace
        from vehicle_execution.ros.mpc_client import MpcClient
        fake=SimpleNamespace(result=None)
        fake.publisher=SimpleNamespace(publish=lambda _:setattr(fake,'result',dict(acceleration=0,steer=0)))
        fake.executor_instance=SimpleNamespace(spin_once=lambda **kw:None)
        with self.assertRaisesRegex(RuntimeError,'Unexpected MPC startup reply'):
            MpcClient._wait_transport_ready(fake,time.monotonic()+1)

    def test_tf_retry_runs_when_ros_simulation_clock_is_paused(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State,Config
        node=MpcNode();messages=[];executor=SingleThreadedExecutor()
        class Capture:
            def publish(self,message):messages.append(json.loads(message.data))
        try:
            node.set_parameters([Parameter('use_sim_time',value=True)])
            self.assertEqual(node.get_clock().now().nanoseconds,0)
            node.publisher=Capture();executor.add_node(node)
            request=dict(request_id='paused-ros-clock',stamp=1_000_000_000,state=asdict(State()),
                path=[[0,0],[12,0]],config=asdict(Config()),previous_steer=0,
                expires_monotonic_s=time.monotonic()+.08)
            node.receive(String(data=json.dumps(request)));self.assertFalse(messages)
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
            transform.header.stamp.sec=1;transform.transform.rotation.w=1
            node.buffer.set_transform(transform,'test')
            while not messages and time.monotonic()<request['expires_monotonic_s']:
                executor.spin_once(timeout_sec=.005)
            self.assertTrue(messages);self.assertIn('acceleration',messages[0])
            self.assertEqual(node.get_clock().now().nanoseconds,0)
        finally:executor.shutdown();executor.remove_node(node);node.destroy_node()

    def test_tf_retry_timer_uses_monotonic_clock(self):
        from rclpy.clock import ClockType
        from vehicle_execution.ros.mpc_node import MpcNode
        node=MpcNode()
        try:self.assertEqual(node.timer.clock.clock_type,ClockType.STEADY_TIME)
        finally:node.destroy_node()

    def test_expired_pending_request_is_rejected_before_tf_lookup(self):
        from unittest.mock import patch
        from vehicle_execution.ros.mpc_node import MpcNode
        node=MpcNode();messages=[]
        class Capture:
            def publish(self,msg):messages.append(json.loads(msg.data))
        try:
            node.publisher=Capture()
            node.pending=(dict(request_id='expired-before-tf',stamp=1_000_000_000,
                expires_monotonic_s=time.monotonic()-1),time.monotonic()-1)
            with patch.object(node.buffer,'lookup_transform',side_effect=AssertionError('expired TF lookup')):
                node.compute()
            self.assertEqual(messages[0]['error'],'MPC_EXPIRED_REQUEST')
            self.assertNotIn('acceleration',messages[0]);self.assertIsNone(node.pending)
        finally:node.destroy_node()

    def test_valid_request_computes_in_receive_without_timer_dispatch(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State,Config
        node=MpcNode();messages=[]
        class Capture:
            def publish(self,message):messages.append(json.loads(message.data))
        try:
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
            transform.header.stamp.sec=1;transform.transform.rotation.w=1
            node.buffer.set_transform(transform,'test');node.publisher=Capture()
            request=dict(request_id='immediate',stamp=1_000_000_000,state=asdict(State()),path=[[0,0],[12,0]],
                config=asdict(Config()),previous_steer=0,expires_monotonic_s=time.monotonic()+.08)
            node.receive(String(data=json.dumps(request)))
            self.assertEqual(len(messages),1)
            self.assertIn('acceleration',messages[0]);self.assertIsNone(node.pending)
        finally:node.destroy_node()

    def test_immediate_request_missing_tf_retries_exact_stamp_when_available(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State,Config
        node=MpcNode();messages=[]
        class Capture:
            def publish(self,message):messages.append(json.loads(message.data))
        try:
            node.publisher=Capture()
            request=dict(request_id='tf-later',stamp=1_000_000_000,state=asdict(State()),path=[[0,0],[12,0]],
                config=asdict(Config()),previous_steer=0,expires_monotonic_s=time.monotonic()+.08)
            node.receive(String(data=json.dumps(request)))
            self.assertFalse(messages);self.assertEqual(node.pending[0]['request_id'],'tf-later')
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
            transform.header.stamp.sec=1;transform.transform.rotation.w=1
            node.buffer.set_transform(transform,'test');node.compute()
            self.assertEqual(len(messages),1);self.assertIn('acceleration',messages[0])
            self.assertEqual(messages[0]['diagnostic']['tf_stamp_ns'],1_000_000_000)
        finally:node.destroy_node()

    def test_dynamic_fcs_missing_actual_steer_emits_error_not_control(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State,Config,create_controller
        node=MpcNode();messages=[]
        class Capture:
            def publish(self,message):messages.append(json.loads(message.data))
        try:
            node.controller=create_controller('baseline',dict(reference_mode='arc_length',curve_heading_budget_rad=.1,
                steering_response_s=1.01,acceleration_profile='target_hold',steering_prediction='first_order'))
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
            transform.header.stamp.sec=1;transform.transform.rotation.w=1
            node.buffer.set_transform(transform,'test');node.publisher=Capture()
            node.pending=(dict(request_id='missing-steer',stamp=1_000_000_000,state=asdict(State()),path=[[0,0],[12,0]],
                config=asdict(Config()),previous_steer=0,desired_speed_mps=.8),time.monotonic())
            node.compute()
            self.assertEqual(messages[0]['error'],'MISSING_OR_INVALID_STEERING_FEEDBACK')
            self.assertNotIn('acceleration',messages[0])
        finally:node.destroy_node()

    def test_task_speed_is_forwarded_and_not_leaked_into_next_request(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from std_msgs.msg import String
        from vehicle_execution.ros.mpc_client import MpcClient
        from vehicle_execution.control import State,Config
        now=[100.];captured=[];fake=SimpleNamespace(stamp=123,waiting=None,result=None)
        def publish(message):captured.append(json.loads(message.data))
        def spin_once(timeout_sec):
            now[0]+=.001;request=captured[-1]
            MpcClient.receive(fake,String(data=json.dumps(dict(request_id=request['request_id'],stamp=123,
                acceleration=0,steer=0,diagnostic={}))))
        fake.publisher=SimpleNamespace(publish=publish)
        fake.executor_instance=SimpleNamespace(spin_once=spin_once)
        with patch('vehicle_execution.ros.mpc_client.time.monotonic',side_effect=lambda:now[0]):
            MpcClient.__call__(fake,State(),[[0,0],[12,0]],0,Config(),desired_speed_mps=.5)
            MpcClient.__call__(fake,State(),[[0,0],[12,0]],0,Config())
        self.assertEqual(captured[0]['desired_speed_mps'],.5)
        self.assertNotIn('desired_speed_mps',captured[1])

    def test_task_speed_reaches_real_mpc_node_computation(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State,Config
        node=MpcNode();messages=[]
        class Capture:
            def publish(self,message):messages.append(json.loads(message.data))
        try:
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
            transform.header.stamp.sec=1;transform.transform.rotation.w=1
            node.buffer.set_transform(transform,'test');node.publisher=Capture()
            node.pending=(dict(request_id='speed',stamp=1_000_000_000,state=asdict(State()),
                path=[[0,0],[12,0]],config=asdict(Config()),previous_steer=0,desired_speed_mps=.5),time.monotonic())
            node.compute()
            self.assertNotIn('error',messages[0])
            self.assertEqual(messages[0]['diagnostic']['target_speed_mps'],.5)
            self.assertEqual(messages[0]['diagnostic']['desired_speed_source'],'task')
        finally:node.destroy_node()

    def test_tf_state_mismatch_never_emits_control(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State, Config
        node = MpcNode()
        messages = []
        class Capture:
            def publish(self, message):
                messages.append(json.loads(message.data))
        try:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = 'world', 'rear_axle'
            transform.header.stamp.sec = 1
            transform.transform.rotation.w = 1
            node.buffer.set_transform(transform, 'test')
            node.publisher = Capture()
            node.pending = (dict(request_id='mismatch', stamp=1_000_000_000,
                                 state=asdict(State(x_m=1)), path=[[0,0],[5,0]],
                                 config=asdict(Config()), previous_steer=0), time.monotonic())
            node.compute()
            self.assertEqual(messages[0]['error'], 'TF_STATE_MISMATCH')
            self.assertNotIn('acceleration', messages[0])
        finally:
            node.destroy_node()
    def test_client_drops_late_wrong_id_and_bad_numeric_results(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from std_msgs.msg import String
        from vehicle_execution.ros.mpc_client import MpcClient
        from vehicle_execution.control import State, Config
        for mode in ('valid', 'late', 'wrong_id', 'bad_numeric', 'bad_stamp'):
            clock = [100.0]
            request = {}
            fake = SimpleNamespace(stamp=123, waiting=None, result=None)
            def publish(message):
                request.update(json.loads(message.data))
            def spin_once(timeout_sec):
                clock[0] += 0.1 if mode == 'late' else 0.005
                result = dict(request_id='old' if mode == 'wrong_id' else request['request_id'],
                              stamp=999 if mode == 'bad_stamp' else 123,
                              acceleration=999 if mode == 'bad_numeric' else 0,
                              steer=0, diagnostic={'server_elapsed_s':.02})
                MpcClient.receive(fake, String(data=json.dumps(result)))
            fake.publisher = SimpleNamespace(publish=publish)
            fake.executor_instance = SimpleNamespace(spin_once=spin_once)
            with self.subTest(mode=mode), patch('vehicle_execution.ros.mpc_client.time.monotonic', side_effect=lambda: clock[0]):
                if mode == 'valid':
                    result = MpcClient.__call__(fake, State(), [[0, 0]], 0, Config())
                    self.assertLess(result[2]['control_round_trip_s'], 0.08)
                else:
                    with self.assertRaises(ValueError) as caught:
                        MpcClient.__call__(fake, State(), [[0, 0]], 0, Config())
                    if mode=='late':
                        self.assertEqual(caught.exception.diagnostic['response_received'],1)
                        self.assertAlmostEqual(caught.exception.diagnostic['result_received_monotonic_s'],100.1)
                        self.assertEqual(caught.exception.diagnostic['received_server_timing']['server_elapsed_s'],.02)
                self.assertIsNone(fake.waiting)

    def test_actuator_guard_rejects_bad_commands_and_expires_independently(self):
        from types import SimpleNamespace
        from geometry_msgs.msg import Twist
        from vehicle_execution.ros.actuator_guard import ActuatorGuard
        from vehicle_execution.control import Config
        outputs = []
        fake = SimpleNamespace(config=Config(), invalid=0, accepted=0, timeouts=0,
                               expired=False, timeout_s=0.25, last_command=time.monotonic()-1,
                               forward=lambda v, w: outputs.append((v, w)), save_status=lambda: None)
        ActuatorGuard.watchdog(fake)
        ActuatorGuard.watchdog(fake)
        self.assertEqual(fake.timeouts, 1)
        self.assertEqual(outputs[-1], (0, 0))
        message = Twist()
        message.linear.x = 0.2
        ActuatorGuard.command(fake, message)
        self.assertFalse(fake.expired)
        self.assertEqual(outputs[-1], (0.2, 0.0))
        message.angular.z = -0.05
        ActuatorGuard.command(fake, message)
        self.assertEqual(outputs[-1], (0.2, -0.05))
        last = fake.last_command
        for value in (-1, math.nan, 999):
            message.linear.x = value
            ActuatorGuard.command(fake, message)
            self.assertEqual(fake.last_command, last)
            self.assertEqual(outputs[-1], (0, 0))
        self.assertEqual(fake.invalid, 3)

    def test_observation_timeout_is_sticky_and_resets_stop_dwell(self):
        from types import SimpleNamespace
        from threading import Condition
        from vehicle_execution.execution.wall_budget import RunnerWallBudget
        from vehicle_execution.ros.vehicle_node import VehicleNode
        from vehicle_execution.execution import Execution
        from vehicle_execution.control import State
        engine = Execution(routes=make_routes())
        action = engine.navigate_to('r', engine.episode_id, 'A')
        engine.actions[action['action_id']]['settled_since'] = 0
        stops = []
        fake = SimpleNamespace(last_received=time.monotonic()-2, engine=engine, done=False,
                               started_wall=time.monotonic(), stop=lambda: stops.append(True),
                               facade=SimpleNamespace(condition=Condition()),
                               wall_budget=RunnerWallBudget(False, time.monotonic()))
        VehicleNode.watchdog(fake)
        self.assertIsNone(engine.actions[action['action_id']]['settled_since'])
        self.assertEqual(engine.actions[action['action_id']]['pending'], ('failed', 'STALE_OBSERVATION'))
        engine.valid = True
        row = engine.step(State(speed_mps=0.2), 3.0)
        self.assertEqual(row['diagnostic']['solver_status'], 'stopping')
        self.assertIsNotNone(engine.active)
        engine.step(State(), 3.1)
        self.assertIsNotNone(engine.active)
        engine.step(State(), 3.7)
        self.assertEqual(engine.get_action(engine.episode_id, action['action_id'])['state'], 'failed')
    def test_malformed_requests_do_not_kill_node_and_valid_message_is_accepted(self):
        from dataclasses import asdict
        from std_msgs.msg import String
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import State, Config
        node = MpcNode()
        try:
            for text in ('{broken', '[]', '{"request_id":"bad"}', '{"state":NaN}'):
                node.receive(String(data=text))
            self.assertEqual(node.rejected_messages, 4)
            self.assertIsNone(node.pending)
            request = dict(request_id='valid', stamp=1, state=asdict(State()), path=[[0, 0], [5, 0]],
                           previous_steer=0, config=asdict(Config()), expires_monotonic_s=time.monotonic()+0.08)
            node.receive(String(data=json.dumps(request)))
            self.assertEqual(node.pending[0]['request_id'], 'valid')
        finally:
            node.destroy_node()

    def test_bad_observation_never_publishes_tf_or_refreshes_health(self):
        from types import SimpleNamespace
        from nav_msgs.msg import Odometry
        from vehicle_execution.ros.vehicle_node import VehicleNode
        from vehicle_execution.execution import Execution
        transforms, stops = [], []
        engine = Execution(routes=make_routes())
        action = engine.navigate_to('r', engine.episode_id, 'A')
        fake = SimpleNamespace(last_valid_stamp_ns=2_000_000_000, last_received=123,
                               rejected_observations=0, last_observation_error=None, engine=engine,
                               tf_broadcaster=SimpleNamespace(sendTransform=transforms.append),
                               stop=lambda: stops.append(True))
        message = Odometry()
        message.header.frame_id, message.child_frame_id = 'world', 'rear_axle'
        message.header.stamp.sec = 1
        message.pose.pose.orientation.w = 1
        VehicleNode._on_odometry(fake, message)
        self.assertEqual(transforms, [])
        self.assertEqual(fake.last_received, 123)
        self.assertFalse(engine.valid)
        self.assertEqual(engine.actions[action['action_id']]['pending'], ('failed', 'STALE_OBSERVATION'))
        self.assertEqual(len(stops), 1)
    @classmethod
    def setUpClass(cls):
        import rclpy
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        import rclpy
        rclpy.try_shutdown()

    def test_tf_rotated_translated_path_preserves_mpc_choice(self):
        from dataclasses import asdict
        from geometry_msgs.msg import TransformStamped
        from vehicle_execution.ros.mpc_node import MpcNode
        from vehicle_execution.control import Config, State, control
        from route_fixtures import plan
        node = MpcNode()
        try:
            state = State(2, 3, math.pi / 2, 0.5)
            cfg = Config()
            path = plan(state, (0, 8), cfg)
            transform = TransformStamped()
            transform.header.frame_id = 'world'
            transform.child_frame_id = 'rear_axle'
            transform.header.stamp.sec = 10
            transform.transform.translation.x = state.x_m
            transform.transform.translation.y = state.y_m
            transform.transform.rotation.z = math.sin(state.yaw_rad / 2)
            transform.transform.rotation.w = math.cos(state.yaw_rad / 2)
            node.buffer.set_transform(transform, 'test')
            messages = []
            class Capture:
                def publish(self, msg):
                    messages.append(json.loads(msg.data))
            node.publisher = Capture()
            node.pending = (dict(request_id='rotation', stamp=10_000_000_000,
                                 state=asdict(state), path=path, previous_steer=0.1,
                                 config=asdict(cfg)), time.monotonic())
            node.compute()
            result = messages[0]
            self.assertNotIn('error', result)
            expected = control(state, path, 0.1, cfg)
            self.assertAlmostEqual(result['acceleration'], expected[0])
            self.assertAlmostEqual(result['steer'], expected[1])
            self.assertEqual(result['diagnostic']['control_frame'], 'rear_axle')
            for field in ('server_queue_and_tf_wait_s', 'server_tf_lookup_s',
                          'server_reference_transform_s', 'server_controller_s'):
                self.assertGreaterEqual(result['diagnostic'][field], 0)
                self.assertLessEqual(result['diagnostic'][field], result['diagnostic']['server_elapsed_s'])
        finally:
            node.destroy_node()

    def test_missing_tf_returns_error_instead_of_control(self):
        from vehicle_execution.ros.mpc_node import MpcNode
        node = MpcNode()
        messages = []
        class Capture:
            def publish(self, msg):
                messages.append(json.loads(msg.data))
        try:
            node.publisher = Capture()
            node.pending = (dict(request_id='missing', stamp=1_000_000_000,
                expires_monotonic_s=time.monotonic()+.08), time.monotonic())
            node.compute()
            self.assertFalse(messages)
            node.pending[0]['expires_monotonic_s']=time.monotonic()-1
            node.compute()
            self.assertEqual(messages[0]['error'], 'MPC_EXPIRED_REQUEST')
            self.assertNotIn('acceleration', messages[0])
        finally:
            node.destroy_node()

    def test_xacro_overrides_match_controller_and_geometry(self):
        import shutil
        import xml.etree.ElementTree as ET
        root = Path(__file__).resolve().parents[1]
        spec = importlib.util.spec_from_file_location('expand_description', root / 'scripts/expand_description.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as temporary:
            module.root = Path(temporary)
            (module.root / 'description').mkdir()
            (module.root / 'simulation').mkdir()
            shutil.copy(root / 'description/vehicle.urdf.xacro', module.root / 'description')
            cfg = module.expand(dict(wheelbase='1.2', track='1.0', wheel_radius='0.25', max_speed='0.8'))
            robot = ET.parse(module.root / 'description/vehicle.urdf').getroot()
            joint = robot.find("joint[@name='front_left_steer']/origin")
            self.assertEqual([float(x) for x in joint.attrib['xyz'].split()], [1.2, 0.5, 0])
            self.assertEqual(cfg.wheelbase, 1.2)
            self.assertEqual(cfg.max_speed, 0.8)
            plugin = robot.find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
            self.assertEqual(float(plugin.findtext('min_velocity')), -0.8)
            radius = robot.find("link[@name='rear_left']/collision/geometry/cylinder").attrib['radius']
            self.assertEqual(float(radius), 0.25)
