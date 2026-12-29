"""Small internal ROS transport; correlated requests, bounded wait, no cached commands."""
from dataclasses import asdict
import json
import time
import uuid
import os

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from vehicle_execution.control_contract import decode_object, control_budget, validate_response, ControlFailure, failure_timing_evidence


class MpcClient(Node):
    # 执行侧的远程控制器接口，与 ros_node 的车辆状态接入职责不同。
    # 该 ROS 节点与 VehicleNode 同进程，MpcNode 才是独立计算进程。
    def __init__(self):
        super().__init__('vehicle_mpc_client')
        self.supports_desired_speed=(os.environ.get('VEHICLE_CONTROLLER','baseline') in ('baseline','stanley'))
        self.publisher = self.create_publisher(String, '/vehicle/mpc/request', 10)
        self.subscription = self.create_subscription(String, '/vehicle/mpc/result', self.receive, 10)
        self.waiting = None
        self.result = None
        self.stamp = None
        # 独立 executor 在同步等待期间接收结果，避免嵌套使用主节点的 executor。
        self.executor_instance = SingleThreadedExecutor()
        self.executor_instance.add_node(self)
        deadline = time.monotonic() + 10
        while self.publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                self.destroy_node()
                raise RuntimeError('MPC node discovery timeout')
            self.executor_instance.spin_once(timeout_sec=0.05)
        try:
            self._wait_transport_ready(deadline)
        except Exception:
            self.destroy_node()
            raise

    def _wait_transport_ready(self, deadline):
        """An invalid, control-free schema must round-trip before motion starts."""
        self.waiting='startup-'+uuid.uuid4().hex
        self.result=None
        next_publish=0.
        while time.monotonic()<deadline:
            if time.monotonic()>=next_publish:
                self.publisher.publish(String(data=json.dumps(dict(request_id=self.waiting))))
                next_publish=time.monotonic()+.25
            if self.result is not None:
                if (self.result.get('error')!='MPC_INVALID_REQUEST' or 'acceleration' in self.result or 'steer' in self.result):
                    raise RuntimeError('Unexpected MPC startup reply')
                self.waiting=None;self.result=None
                return
            self.executor_instance.spin_once(timeout_sec=min(.05,max(0.,deadline-time.monotonic())))
        raise RuntimeError('MPC transport readiness timeout')

    def receive(self, message):
        # 只接收当前请求的结果，迟到的旧响应不作为下一周期的控制指令。
        try:
            result = decode_object(message.data)
        except ValueError:
            return
        if self.waiting is not None and result.get('request_id') == self.waiting:
            self.result = result
            self.result_received_monotonic_s = time.monotonic()

    def __call__(self, state, path, previous_steer, config, *, desired_speed_mps=None):
        # 把跨进程通信包装为 controller(state, path, previous_steer, config) 调用。
        # stamp 是观测仿真时间；deadline 是同机单调墙钟，二者不能混用。
        started = time.monotonic()
        if desired_speed_mps is not None:
            from vehicle_execution.control_contract import validate_desired_speed
            validate_desired_speed(desired_speed_mps)
            if not getattr(self,'supports_desired_speed',True):
                raise ValueError('DESIRED_SPEED_REQUIRES_PYTHON_BASELINE')
        deadline = started + control_budget(config)
        self.waiting = uuid.uuid4().hex
        self.result = None
        self.result_received_monotonic_s = None
        request = dict(request_id=self.waiting, stamp=self.stamp, state=asdict(state),
                       path=path, previous_steer=previous_steer, config=asdict(config),
                       expires_monotonic_s=deadline, sent_monotonic_s=started)
        if getattr(self, 'measured_steer', None) is not None:
            request['measured_steer'] = self.measured_steer
        if desired_speed_mps is not None:
            request['desired_speed_mps'] = desired_speed_mps
        published = started
        try:
            self.publisher.publish(String(data=json.dumps(request, allow_nan=False)))
            published = time.monotonic()
            while self.result is None and time.monotonic() < deadline:
                self.executor_instance.spin_once(timeout_sec=max(0.0, min(0.005, deadline-time.monotonic())))
            if self.result is None or time.monotonic() > deadline:
                raise ValueError('MPC_TIMEOUT')
            # 请求 ID、观测时间戳、有限数值和控制边界全部通过后才返回执行层。
            acceleration, steer, diagnostic = validate_response(self.result, self.waiting, self.stamp, config)
            finished = time.monotonic()
            if finished > deadline:
                raise ValueError('MPC_TIMEOUT')
            elapsed = finished-started
            diagnostic.update(control_round_trip_s=elapsed, control_budget_s=control_budget(config),
                              mpc_request_id=self.waiting, client_started_monotonic_s=started,
                              result_received_monotonic_s=self.result_received_monotonic_s,
                              client_publish_s=published-started,
                              client_receive_to_return_s=finished-self.result_received_monotonic_s,
                              transport_and_client_s=max(0.0, elapsed-diagnostic.get('server_elapsed_s', 0.0)))
            return acceleration, steer, diagnostic
        except (ValueError, RuntimeError) as error:
            finished=time.monotonic()
            evidence=failure_timing_evidence(self.result,self.result_received_monotonic_s,finished,self.waiting)
            raise ControlFailure(str(error), finished-started, control_budget(config),
                                 dict(client_publish_s=published-started,
                                      mpc_request_id=self.waiting, client_started_monotonic_s=started,
                                      response_received=int(self.result is not None),**evidence)) from error
        finally:
            self.waiting = None

    def destroy_node(self):
        self.executor_instance.remove_node(self)
        self.executor_instance.shutdown(timeout_sec=0)
        return super().destroy_node()
