"""Independent finite-control-set MPC with timestamped tf2 path conversion."""
import json
import time
import math
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from vehicle_execution.ros.transforms import transform_path

from vehicle_execution.control import Config, State, create_controller
from vehicle_execution.ros.lifecycle import run_node
from vehicle_execution.control_contract import decode_object, validate_request, validate_control, control_budget
from vehicle_execution.observability.request_trace import RequestTrace


def trace(node,event,request,**details):
    recorder=getattr(node,'request_trace',None)
    if recorder is not None:recorder.record(event,request,**details)


class MpcNode(Node):
    # 独立控制计算服务：消费请求和 TF，输出加速度/转角，不发布车辆实测 TF 或 cmd_vel。
    def __init__(self):
        super().__init__('vehicle_mpc')
        runtime=os.environ.get('VEHICLE_RUNTIME_DIR')
        self.trace_directory=Path(runtime) if runtime else None
        self.request_trace=RequestTrace() if runtime else None
        if self.trace_directory is not None:
            from rclpy.utilities import get_rmw_implementation_identifier
            metadata=dict(node_implementation='python',rmw=get_rmw_implementation_identifier(),
                          publication_mode=os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE','default'),
                          xml_qos_override=os.environ.get('RMW_FASTRTPS_USE_QOS_FROM_XML','0'))
            (self.trace_directory/'mpc-runtime.json').write_text(json.dumps(metadata,indent=2))
        self.controller_name = os.environ.get('VEHICLE_CONTROLLER', 'baseline')
        settings_path = os.environ.get('VEHICLE_CONTROLLER_CONFIG')
        settings = json.loads(Path(settings_path).read_text(encoding='utf-8')) if settings_path else None
        self.controller = create_controller(self.controller_name, settings)
        core = os.environ.get('VEHICLE_MPC_CORE', 'python')
        self.core_backend = core
        if core == 'cpp':
            if self.controller_name != 'baseline':
                raise ValueError('CPP_CORE_BASELINE_ONLY')
            from vehicle_execution.control.native import NativeBaseline
            self.controller = NativeBaseline(Path(os.environ['VEHICLE_RUNTIME_DIR'])/'libvehicle_baseline_core.so',settings)
        elif core != 'python':
            raise ValueError('UNKNOWN_MPC_CORE')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(String, '/vehicle/mpc/result', 10)
        self.subscription = self.create_subscription(String, '/vehicle/mpc/request', self.receive, 10)
        self.pending = None
        self.rejected_messages = 0
        # Retry scheduling and request expiry share monotonic time semantics.
        # ROS/system-clock adjustments must not postpone a pending TF retry.
        self.retry_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.005, self.compute, clock=self.retry_clock)

    def receive(self, message):
        received = time.monotonic()
        receive_thread_cpu = time.thread_time()
        receive_process_cpu = time.process_time()
        # 先限制输入和计算时限；只保留一个待计算请求，避免积压后执行过期控制。
        try:
            request = decode_object(message.data)
        except ValueError:
            self.rejected_messages += 1
            return
        trace(self,'received',request,callback_entered_monotonic_s=received)
        try:
            config = validate_request(request)
            if request['expires_monotonic_s'] <= time.monotonic():
                raise ValueError('MPC_EXPIRED_REQUEST')
            if request['expires_monotonic_s'] > time.monotonic()+control_budget(config)+0.01:
                raise ValueError('MPC_INVALID_DEADLINE')
        except ValueError as error:
            self.rejected_messages += 1
            if isinstance(request.get('request_id'), str):
                self.reply(request, dict(error=str(error)))
            return
        trace(self,'validated',request,receive_wall_s=time.monotonic()-received,
              receive_thread_cpu_s=time.thread_time()-receive_thread_cpu,
              receive_process_cpu_s=time.process_time()-receive_process_cpu)
        if self.pending is not None:
            self.reply(self.pending[0], dict(error='MPC_SUPERSEDED'))
        self.pending = (request, received)
        self.pending_timing=(request['request_id'],time.monotonic(),time.thread_time(),time.process_time())
        trace(self,'pending_queued',request)
        # A valid request must not wait for a second executor/timer dispatch.
        # Exact-stamp TF may still be in flight; compute() then keeps pending
        # for the existing bounded timer retry instead of using latest TF.
        trace(self,'immediate_compute',request)
        self.compute()

    def reply(self, request, result):
        encode_started = time.monotonic()
        result.update(request_id=request.get('request_id'), stamp=request.get('stamp'))
        message = String(data=json.dumps(result, allow_nan=False))
        publish_started = time.monotonic()
        thread_started = time.thread_time()
        process_started = time.process_time()
        self.publisher.publish(message)
        published = time.monotonic()
        thread_elapsed = time.thread_time()-thread_started
        process_elapsed = time.process_time()-process_started
        # Memory-only tracing: keep file I/O outside the control callback.
        trace(self,'reply_published',request,error=result.get('error'),diagnostic=result.get('diagnostic',{}),
              encode_wall_s=publish_started-encode_started,
              publish_wall_s=published-publish_started,
              publish_thread_cpu_s=thread_elapsed,publish_process_cpu_s=process_elapsed,
              publish_finished_monotonic_s=published)

    def compute(self):
        if self.pending is None:
            return
        request, received = self.pending
        started = time.monotonic()
        queued=getattr(self,'pending_timing',None)
        queue_timing={}
        if queued and queued[0]==request['request_id']:
            queue_timing=dict(pending_wall_s=started-queued[1],
                pending_thread_cpu_s=time.thread_time()-queued[2],
                pending_process_cpu_s=time.process_time()-queued[3])
        trace(self,'compute_start',request,**queue_timing)
        timing = dict(server_queue_and_tf_wait_s=started-received)
        try:
            deadline = request.get('expires_monotonic_s', received + 0.5)
            if time.monotonic() >= deadline:
                raise ValueError('MPC_EXPIRED_REQUEST')
            stamp = Time(nanoseconds=request['stamp'])
            # 必须使用观测时刻的 world → rear_axle 坐标转换，不能直接拿最新 TF。
            transform = self.buffer.lookup_transform('rear_axle', 'world', stamp)
            world_pose = self.buffer.lookup_transform('world', 'rear_axle', stamp).transform
            transformed = time.monotonic()
            timing['server_tf_lookup_s'] = transformed-started
            if time.monotonic() >= deadline:
                raise ValueError('MPC_EXPIRED_REQUEST')
            state_request = request['state']
            q = world_pose.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            yaw_error = math.atan2(math.sin(yaw-state_request['yaw_rad']), math.cos(yaw-state_request['yaw_rad']))
            if (math.hypot(world_pose.translation.x-state_request['x_m'], world_pose.translation.y-state_request['y_m']) > 0.001
                    or abs(yaw_error) > 0.001):
                raise ValueError('TF_STATE_MISMATCH')
            # 校验 TF 与请求位姿一致后，将世界坐标参考点变到当前车辆坐标系。
            translation, rotation = transform.transform.translation, transform.transform.rotation
            path = transform_path(request['path'], (translation.x, translation.y, translation.z),
                                  (rotation.x, rotation.y, rotation.z, rotation.w), deadline)
            cfg = Config(**request['config'])
            # 局部车体系中车辆位于原点、朝向为 0，保留实测速度进行运动预测。
            state = State(speed_mps=request['state']['speed_mps'])
            prepared = time.monotonic()
            timing['server_reference_transform_s'] = prepared-transformed
            trace(self,'controller_start',request)
            if request.get('desired_speed_mps') is not None and self.controller_name not in ('baseline','stanley'):
                raise ValueError('DESIRED_SPEED_REQUIRES_PYTHON_BASELINE')
            if self.controller_name == 'qp' and self.controller.settings.steering_time_constant_s:
                accel, steer, diagnostic = self.controller(state, path, request['previous_steer'], cfg,
                                                           measured_steer=request.get('measured_steer'))
            else:
                speed_options={}
                if request.get('desired_speed_mps') is not None:
                    speed_options['desired_speed_mps']=request['desired_speed_mps']
                if getattr(self.controller,'requires_measured_steer',False):
                    speed_options['measured_steer']=request.get('measured_steer')
                accel, steer, diagnostic = self.controller(state, path, request['previous_steer'], cfg, **speed_options)
            timing['server_controller_s'] = time.monotonic()-prepared
            validate_control(accel, steer, diagnostic, cfg)
            if time.monotonic() >= deadline:
                raise ValueError('MPC_COMPUTE_DEADLINE')
            diagnostic.update(controller_node='vehicle_mpc', control_frame='rear_axle',
                              controller_backend=self.controller_name, prediction_frame='rear_axle',
                              tf_stamp_ns=request['stamp'], server_elapsed_s=time.monotonic()-received)
            diagnostic.update(timing)
            result = dict(acceleration=accel, steer=steer, diagnostic=diagnostic)
        except TransformException as error:
            trace(self,'tf_wait',request,detail=str(error))
            # TF 可能比请求稍晚到达：预算内留待下次 timer 重试，超时才返回失败。
            if time.monotonic() < deadline:
                return
            result = dict(error='TF_UNAVAILABLE', detail=str(error))
        except (ValueError, TypeError, KeyError, IndexError, OverflowError) as error:
            result = dict(error=str(error) if isinstance(error, ValueError) else 'MPC_INVALID_REQUEST')
        self.pending = None
        if 'error' in result:
            result['diagnostic'] = dict(timing, server_elapsed_s=time.monotonic()-received)
        self.reply(request, result)

    def destroy_node(self):
        if getattr(self,'trace_directory',None) is not None:
            try:
                self.request_trace.save(self.trace_directory)
            except (OSError,ValueError) as error:
                self.get_logger().error('Optional request trace save failed: '+type(error).__name__)
        return super().destroy_node()


def main():
    run_node(MpcNode)


if __name__ == '__main__':
    main()
