"""ROS 2 / Gazebo integration runner using actual ground-truth odometry.

ROS adapters are isolated in ros/; model and execution tests do not require ROS.
"""
import argparse
import json
import math
from pathlib import Path
import time
import hashlib
import os
import signal
import threading

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from vehicle_execution.ros.mpc_client import MpcClient
from nav_msgs.msg import Path as RosPath
from vehicle_execution.ros.messages import reference_message, latched_qos
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from vehicle_execution.ros.joint_reader import JointReader
from vehicle_execution.observability.steering import SteeringFeedback

from vehicle_execution.control import State
from vehicle_execution.execution.engine import Execution
from vehicle_execution.execution.wall_budget import RunnerWallBudget
from vehicle_execution.observability.recording import Recorder
from vehicle_execution.execution.api import Facade, start_server
from vehicle_execution.control_contract import validated_state
from vehicle_execution.control_contract import load_route_document


class VehicleNode(Node):
    # ROS 适配主入口：接入实测状态、发布 TF、驱动 Execution、转换并发送控制指令。
    # MPC 算法在独立进程中执行，本节点通过 MpcClient 调用它。
    def __init__(self, target, output, scenario, port=0, serve=False, routes_file=None):
        super().__init__("vehicle_execution")
        from vehicle_execution.control import Config
        from dataclasses import replace
        project = Path(__file__).resolve().parents[3]
        self.runtime_dir = Path(os.environ.get('VEHICLE_RUNTIME_DIR', project / 'simulation'))
        config_path = self.runtime_dir / 'control-config.json'
        cfg = Config(**json.loads(config_path.read_text(encoding='utf-8')))
        # 路线来自外部文件；启动脚本可生成测试输入，本节点不承担路径规划。
        routes,route_speeds = load_route_document(routes_file or self.runtime_dir / 'test-routes.json')
        self.engine = Execution(targets={name: path[-1] for name, path in routes.items()},
                                config=replace(cfg, timeout=3.0) if scenario == "timeout" else cfg,
                                routes=routes,route_speeds=route_speeds)
        try:
            self.mpc = MpcClient()
        except Exception:
            self.destroy_node()
            raise
        # Execution 只认识可调用的控制器，不需要知道请求/响应 topic 的细节。
        self.engine.controller = self.mpc
        self.engine.controller_name = os.environ.get('VEHICLE_CONTROLLER', 'baseline')
        controller_config = os.environ.get('VEHICLE_CONTROLLER_CONFIG')
        if controller_config:
            self.engine.controller_settings = json.loads(Path(controller_config).read_text(encoding='utf-8'))
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        # 当前简化 TF 树为 world → rear_axle → chassis，尚未发布完整轮系关节 TF。
        fixed = TransformStamped()
        fixed.header.frame_id = 'rear_axle'
        fixed.child_frame_id = 'chassis'
        fixed.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(fixed)
        self.engine.backend = "gazebo_odometry_publisher"
        self.engine.valid = False
        # Source hashing and initial journal I/O finish before observations can
        # start an action. A cold filesystem must not consume its health budget.
        try:
            self.recorder = Recorder(self.engine, output)
        except Exception:
            self.mpc.destroy_node()
            self.destroy_node()
            raise
        self.facade = Facade(self.engine)
        self.server = start_server(self.facade, port) if port else None
        self.serve = serve
        self.ready = False
        self.target = target
        self.output = output
        self.scenario = scenario
        self.rows = []
        import xml.etree.ElementTree as ET
        model = ET.parse(self.runtime_dir / 'vehicle.urdf').getroot()
        plugin = model.find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
        self.steering_feedback = SteeringFeedback(cfg.wheelbase, float(plugin.findtext('kingpin_width')))
        self.joint_rows = []
        self.action_id = None
        self.last_received = time.monotonic()
        self.started_wall = time.monotonic()
        self.wall_budget = RunnerWallBudget(serve, self.started_wall)
        self.last_control_time = None
        self.last_valid_stamp_ns = None
        self.rejected_observations = 0
        self.last_observation_error = None
        self.done = False
        self.failed = False
        self.injected = False
        self.publisher = self.create_publisher(Twist, "/vehicle/cmd_vel", 10)
        self.reference_publisher = self.create_publisher(RosPath, '/vehicle/reference_path', latched_qos())
        self.last_visualized_action = None
        self.status_publisher = self.create_publisher(String, '/vehicle/execution_status', latched_qos())
        self.subscription = self.create_subscription(Odometry, "/vehicle/ground_truth", self.on_odometry,
                                                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = self.create_timer(0.1, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.joint_reader = JointReader(self.on_joint_state)

    def destroy_node(self):
        if hasattr(self, 'joint_reader'):
            self.joint_reader.close()
        return super().destroy_node()

    def on_joint_state(self, message):
        stamp = message.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
            self.steering_feedback.rejected += 1
            return
        sample = self.steering_feedback.append(stamp.sec*1000000000+stamp.nanosec, message.name, message.position)
        if sample is not None and not self.done:
            self.joint_rows.append(sample)

    def stop(self):
        self.publisher.publish(Twist())

    def watchdog(self):
        # 使用单调墙钟检查反馈中断，避免仿真时钟停住时检测也跟着停止。
        # 失败原因保持在 pending 中，反馈恢复后只验证停稳，不恢复原动作。
        elapsed = time.monotonic() - self.last_received
        if elapsed > 1.0:
            self.stop()
            self.engine.valid = False
            if self.engine.active:
                action = self.engine.actions[self.engine.active]
                action['pending'] = action['pending'] or ('failed', 'STALE_OBSERVATION')
                action['settled_since'] = None
        if self.done:
            return
        with self.facade.condition:
            runner_expired = self.wall_budget.expired(time.monotonic(), self.engine.active)
        if elapsed > 10.0 or runner_expired:
            self.failed = self.done = True
            self.get_logger().error("Observation/runner wall-clock timeout; stop unverified")

    def on_odometry(self, message):
        with self.facade.condition:
            self._on_odometry(message)
            self.facade.condition.notify_all()

    def _on_odometry(self, message):
        # 1. 先校验观测；旧时间戳、错误坐标系或非有限值都不能刷新健康时间。
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1000000000 + stamp.nanosec
        pose, velocity = message.pose.pose, message.twist.twist.linear
        q = pose.orientation
        try:
            if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
                raise ValueError('OBSERVATION_INVALID_STAMP')
            state = validated_state(message.header.frame_id, message.child_frame_id, stamp_ns,
                                    (pose.position.x, pose.position.y, pose.position.z),
                                    (q.x, q.y, q.z, q.w), (velocity.x, velocity.y, velocity.z),
                                    self.last_valid_stamp_ns)
        except ValueError as error:
            self.rejected_observations += 1
            self.last_observation_error = str(error)
            self.engine.valid = False
            if self.engine.active:
                action = self.engine.actions[self.engine.active]
                action['pending'] = action['pending'] or ('failed', 'STALE_OBSERVATION')
                action['settled_since'] = None
            self.stop()
            return
        self.last_valid_stamp_ns = stamp_ns
        sim_time = stamp.sec + stamp.nanosec * 1e-9
        # 2. TF 来自本次有效实测位姿，时间戳与 MPC 请求一致，不来自预测轨迹。
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = 'rear_axle'
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)
        self.last_received = time.monotonic()
        if self.done:
            self.stop()
            return
        joint = self.steering_feedback.at(stamp_ns)
        self.mpc.measured_steer = joint.get('equivalent_steer_rad') if joint['valid'] else None
        needs_joint=(self.engine.controller_settings.get('steering_time_constant_s',0)
                     or self.engine.controller_settings.get('steering_prediction')=='first_order')
        if not self.ready and needs_joint and not joint['valid']:
            self.stop()
            return
        # 仿真时间用于控制步长/动作进度；monotonic 墙钟用于通信与反馈超时。
        self.mpc.stamp = stamp.sec * 1000000000 + stamp.nanosec
        self.last_received = time.monotonic()
        if self.last_control_time is not None and sim_time - self.last_control_time < self.engine.config.dt - 1e-6:
            return
        self.last_control_time = sim_time
        if self.serve and self.engine.active:
            self.action_id = self.engine.active
        action = self.engine.actions.get(self.action_id)
        age = sim_time - action["started"] if action else 0
        if self.scenario == "invalid_observation" and 2 <= age < 4:
            self.engine.valid = False
            self.stop()
            # Invalid source data never serves as motion/arrival evidence.
            self.engine.actions[self.action_id]["pending"] = ("failed", "STALE_OBSERVATION")
            row = self.engine.step(self.engine.state, sim_time)
            self.rows.append(row)
            self.recorder.append(row)
            return
        self.engine.valid = True
        if not self.ready:
            self.engine.state = state
            from dataclasses import asdict
            self.engine.initial_state = asdict(state)
            self.engine.sim_time = sim_time
            self.engine.received_monotonic_s = self.last_received
            if not self.serve:
                result = self.engine.navigate_to("ros-run-1", self.engine.episode_id, self.target)
                self.action_id = result["action_id"]
            self.ready = True
        action = self.engine.actions.get(self.action_id)
        if action and not self.injected and sim_time - action["started"] >= 2.0 and self.scenario == "cancel":
            self.engine.cancel_action("ros-cancel", self.engine.episode_id, self.action_id)
            self.injected = True
        if self.scenario == "solver_failed" and age >= 2:
            self.engine.inject_fault("solver_failed")
        # 3. 实测状态进入执行监督；内部按需请求 MPC，返回 a(m/s²) 和 δ(rad)。
        row = self.engine.step(state, sim_time)
        if self.engine.active and self.engine.active != self.last_visualized_action:
            self.reference_publisher.publish(reference_message(self.engine.actions[self.engine.active]['path'], stamp))
            self.last_visualized_action = self.engine.active
        visual_action = self.engine.active or self.last_visualized_action
        if visual_action:
            action = self.engine.actions[visual_action]
            self.status_publisher.publish(String(data=json.dumps({
                'state': action['state'], 'reason': action['reason_code'],
                'speed_mps': state.speed_mps, 'position_error_m': row['diagnostic'].get('position_error_m'),
                'sim_time_s': sim_time})))
        row["observation"]["source_refs"] = ["gazebo_odometry_publisher"]
        row['diagnostic']['steering_feedback'] = self.steering_feedback.at(stamp_ns)
        row['diagnostic']['measured_yaw_rate_rad_s'] = message.twist.twist.angular.z
        # 4. 将加速度积分成目标线速度，再由自行车模型换算角速度 ω=v*tan(δ)/L。
        # Twist 经独立 actuator_guard 转发到 Gazebo；本节点不直接驱动物理插件。
        command = Twist()
        cfg = self.engine.config
        command.linear.x = max(0.0, min(cfg.max_speed, state.speed_mps + row["control"]["acceleration_mps2"] * cfg.dt))
        command.angular.z = command.linear.x * math.tan(row["control"]["steer_rad"]) / cfg.wheelbase
        if self.scenario == "no_progress":
            command = Twist()  # Controlled actuator failure, not a physical obstacle.
        # Store the exact command handed to the guard, alongside this observation.
        # Next-sample response must be time-aligned; this is not measured speed.
        row['diagnostic']['command_linear_mps'] = command.linear.x
        row['diagnostic']['command_angular_rad_s'] = command.angular.z
        self.rows.append(row)
        self.recorder.append(row)
        self.publisher.publish(command)
        if not self.engine.active and not self.serve:
            status = self.engine.get_action(self.engine.episode_id, self.action_id)
            expected = {"cancel": "cancelled", "timeout": "timed_out", "blocked": "failed",
                        "no_progress": "failed", "invalid_observation": "failed", "solver_failed": "failed"}.get(self.scenario, "succeeded")
            reason = {"cancel": "CANCEL_REQUESTED", "timeout": "EXECUTION_TIMEOUT", "blocked": "NO_PROGRESS",
                      "no_progress": "NO_PROGRESS", "invalid_observation": "STALE_OBSERVATION", "solver_failed": "SOLVER_FAILED"}.get(self.scenario, "GOAL_VERIFIED")
            self.failed = status["state"] != expected or status["reason_code"] != reason or not self.engine._fresh() or state.speed_mps > cfg.stop_speed
            self.done = True
            self.stop()
            self.get_logger().info(json.dumps(status))

    def save(self):
        # 在关闭接口/ROS 前截取结束证据，避免清理耗时使观测过期而误判结果。
        captured = time.monotonic()
        evidence = dict(captured_monotonic_s=captured,
                        measurement_age_s=captured-self.engine.received_monotonic_s,
                        sim_time_s=self.engine.sim_time,
                        stop_verified=self.engine._fresh() and self.engine.state.speed_mps <= self.engine.config.stop_speed)
        if self.recorder is None:
            self.recorder = Recorder(self.engine, self.output)
        self.recorder.close("interrupted" if self.failed else "completed")
        destination = self.recorder.directory
        manifest_path = destination / "manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest.update(backend="gazebo_harmonic_ros_jazzy", scenario=self.scenario)
        manifest['initial_state'] = self.engine.initial_state
        manifest["action_plan"] = [a["point_id"] for a in self.engine.actions.values()]
        # 服务模式的动作在 Recorder 创建后提交，结束时刷新实际路径与新增目标。
        manifest['reference_paths'] = [a['path'] for a in self.engine.actions.values()]
        manifest['reference_desired_speeds_mps'] = [a.get('desired_speed_mps') for a in self.engine.actions.values()]
        manifest['targets'] = self.engine.targets
        manifest['controller_backend'] = self.engine.controller_name
        manifest['controller_settings'] = next((row['diagnostic']['controller_settings'] for row in self.rows
                                                 if 'controller_settings' in row['diagnostic']), self.engine.controller_settings)
        world = self.runtime_dir / 'world.sdf'
        manifest["world_sha256"] = hashlib.sha256(world.read_bytes()).hexdigest()
        project = Path(__file__).resolve().parents[3]
        robot = self.runtime_dir / 'vehicle.urdf' if os.environ.get('VEHICLE_RUNTIME_DIR') else project / 'description/vehicle.urdf'
        manifest["robot_description_format"] = "Xacro -> URDF"
        xacro_source = self.runtime_dir/'vehicle.urdf.xacro' if os.environ.get('VEHICLE_RUNTIME_DIR') else project/'description/vehicle.urdf.xacro'
        manifest["xacro_sha256"] = hashlib.sha256(xacro_source.read_bytes()).hexdigest()
        manifest['runtime_dir'] = str(self.runtime_dir)
        manifest['launch_id'] = os.environ.get('VEHICLE_LAUNCH_ID')
        guard_identity = self.runtime_dir/'actuator-implementation.json'
        if guard_identity.is_file():
            manifest['actuator_implementation'] = json.loads(guard_identity.read_text(encoding='utf-8'))
        core_identity = self.runtime_dir/'mpc-core-implementation.json'
        manifest['mpc_core_implementation'] = (json.loads(core_identity.read_text(encoding='utf-8'))
                                                if core_identity.is_file() else {'backend':'python'})
        node_identity = self.runtime_dir/'mpc-node-implementation.json'
        manifest['mpc_node_implementation'] = (json.loads(node_identity.read_text(encoding='utf-8'))
                                                if node_identity.is_file() else {'backend':'python'})
        manifest["controller_node"] = "vehicle_mpc"
        manifest["tf_tree"] = ["world -> rear_axle", "rear_axle -> chassis"]
        manifest['steering_feedback'] = dict(source='gazebo_joint_state_publisher',
                    topic='/vehicle/joint_states', alignment='latest_past', max_age_s=0.075,
                    wheelbase_m=self.steering_feedback.wheelbase, track_m=self.steering_feedback.track)
        manifest["robot_description_sha256"] = hashlib.sha256(robot.read_bytes()).hexdigest()
        manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        status = self.engine.get_action(self.engine.episode_id, self.action_id) if self.action_id else {"state": "not_started"}
        report = {"status": status, "samples": len(self.rows), "wall_duration_s": time.monotonic()-self.started_wall,
                  "stop_verified": evidence['stop_verified'], 'final_evidence': evidence,
                  "final_state": self.rows[-1]["observation"]["vehicle_state"] if self.rows else None}
        from vehicle_execution.control.metrics import tracking_summary
        report.update(tracking_summary(self.rows))
        report['max_nearest_point_distance_m'] = max((row['diagnostic'].get('nearest_point_distance_m', 0) for row in self.rows), default=None)
        report["max_heading_error_rad"] = max((abs(row["diagnostic"].get("heading_error_rad", 0)) for row in self.rows), default=None)
        report["max_solve_duration_s"] = max((row["diagnostic"].get("solve_duration_s", 0) for row in self.rows), default=None)
        report['max_control_round_trip_s'] = max((row['diagnostic'].get('control_round_trip_s', 0) for row in self.rows), default=None)
        report['rejected_observations'] = self.rejected_observations
        report['last_observation_error'] = self.last_observation_error
        (destination/'joint-states.jsonl').write_text(''.join(json.dumps(s, allow_nan=False)+'\n' for s in self.joint_rows), encoding='utf-8')
        report['joint_state_samples'] = len(self.joint_rows)
        report['rejected_joint_states'] = self.steering_feedback.rejected
        report['aligned_joint_samples'] = sum(bool(row['diagnostic'].get('steering_feedback', {}).get('valid')) for row in self.rows)
        guard_status = self.runtime_dir/'actuator-guard.json'
        # 辅助诊断可能在文件替换期间暂不可读；不以 exists() 结果保证随后读取成功。
        # 明确记录缺失原因，不能让可选诊断读取失败中断报告保存和结果观察。
        try:
            report['actuator_guard'] = json.loads(guard_status.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError) as error:
            report['actuator_guard'] = None
            report['actuator_guard_status_error'] = type(error).__name__
        report["simulation_real_time_ratio"] = ((self.rows[-1]["observation"]["sim_time_s"] - self.rows[0]["observation"]["sim_time_s"]) / report["wall_duration_s"]) if self.rows else None
        import resource
        report["runner_max_rss_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        (destination / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"RUN_DIR={destination}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="A")
    parser.add_argument("--routes", help="External world-frame reference route JSON")
    parser.add_argument("--output", default="runs/gazebo")
    parser.add_argument("--scenario", choices=["normal", "cancel", "timeout", "blocked", "no_progress", "invalid_observation", "solver_failed"], default="normal")
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--serve", action="store_true")
    parser.add_argument('--keep-alive', action='store_true', help='Keep stopped feedback/TF available after result')
    args = parser.parse_args()
    # 信号只设置退出标志；让当前回调结束，再停车和销毁节点，避免发布时上下文已关闭。
    shutdown_requested = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: shutdown_requested.set())
    signal.signal(signal.SIGTERM, lambda *_: shutdown_requested.set())
    if args.serve and not args.port:
        parser.error("--serve requires --port")
    try:
        node = VehicleNode(args.target, args.output, args.scenario, args.port, args.serve, args.routes)
    except Exception:
        rclpy.try_shutdown()
        raise
    saved = False
    try:
        while rclpy.ok() and not node.done and not shutdown_requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
        if args.keep_alive and node.ready and not node.engine.active and not shutdown_requested.is_set():
            node.save()
            saved = True
            print('OBSERVING: result saved; vehicle stopped; close RViz or Ctrl+C to exit.', flush=True)
            while rclpy.ok() and not shutdown_requested.is_set():
                rclpy.spin_once(node, timeout_sec=0.1)
        if shutdown_requested.is_set() and node.engine.active:
            node.failed = True
    except (KeyboardInterrupt, ExternalShutdownException):
        if not saved:
            node.failed = True
    except Exception:
        node.failed = True
        node.engine.valid = False
        raise
    finally:
        if rclpy.ok():
            node.stop()
        node.facade.close()
        if not saved:
            node.save()
        if node.server:
            node.server.shutdown()
            node.server.server_close()
        node.mpc.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
    if node.failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
