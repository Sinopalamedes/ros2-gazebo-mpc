"""Real native ROS request/TF/result probe with synthetic poses; no Gazebo or motion commands."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from vehicle_execution.control import Config,State,create_controller
from vehicle_execution.control.mpc import control
from vehicle_execution.ros.mpc_client import MpcClient


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--label',required=True);parser.add_argument('--settings');a=parser.parse_args()
    root=Path(__file__).resolve().parents[1];out=root/'reports'/a.label;out.mkdir(exist_ok=False)
    log=(out/'server.log').open('w');binary=root/'cpp/build/vehicle_mpc_node'
    env=os.environ.copy();env['VEHICLE_CONTROLLER']='baseline';env['VEHICLE_RUNTIME_DIR']=str(out);env.pop('VEHICLE_CONTROLLER_CONFIG',None)
    settings=json.loads((root/a.settings).read_text()) if a.settings else {}
    expected_controller=create_controller('baseline',settings)
    if a.settings:
        (out/'settings.json').write_text(json.dumps(settings));env['VEHICLE_CONTROLLER_CONFIG']=str(out/'settings.json')
    process=subprocess.Popen([str(binary)],cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();probe=Node('native_mpc_probe');received={};stopped=threading.Event();client=None
    publisher=probe.create_publisher(String,'/vehicle/mpc/request',10)
    def result(message):
        try:
            value=json.loads(message.data);received[value.get('request_id')]=value
        except ValueError:pass
    subscription=probe.create_subscription(String,'/vehicle/mpc/result',result,10)
    executor=SingleThreadedExecutor();executor.add_node(probe)
    def spin():
        while not stopped.is_set():executor.spin_once(timeout_sec=.02)
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    checks=[];report={};paused=False
    def wait(predicate,seconds=3):
        deadline=time.monotonic()+seconds
        while not predicate() and time.monotonic()<deadline:time.sleep(.01)
        return bool(predicate())
    try:
        client=MpcClient();client.stamp=10_000_000_000
        client.measured_steer=.05 if getattr(expected_controller,'requires_measured_steer',False) else None
        assert wait(lambda:publisher.get_subscription_count()>=1 and probe.count_publishers('/vehicle/mpc/result')>=1)
        # Graph discovery alone does not establish first-message delivery latency.
        # An invalid schema has no control side effect and provides an end-to-end acknowledgement.
        publisher.publish(String(data=json.dumps({'request_id':'readiness-probe'})))
        assert wait(lambda:'readiness-probe' in received)
        checks.append(dict(case='transport_ready',passed=received['readiness-probe'].get('error')=='MPC_INVALID_REQUEST'))
        request=dict(request_id='supersede-first',stamp=client.stamp,config=asdict(Config()),state=asdict(State()),path=[[0,0],[3,0]],previous_steer=0.,expires_monotonic_s=time.monotonic()+.08)
        publisher.publish(String(data=json.dumps(request)))
        publisher.publish(String(data=json.dumps(dict(request,request_id='supersede-second'))))
        assert wait(lambda:'supersede-first' in received)
        checks.append(dict(case='superseded',passed=received['supersede-first'].get('error')=='MPC_SUPERSEDED',response=received['supersede-first']))
        time.sleep(.12)
        try:
            client(State(),[[0,0],[3,0]],0.,Config());checks.append(dict(case='missing_tf',passed=False))
        except ValueError as error:checks.append(dict(case='missing_tf',passed=str(error) in ('MPC_TIMEOUT','TF_UNAVAILABLE'),error=str(error),diagnostic=getattr(error,'diagnostic',{})))
        transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
        transform.header.stamp.sec=10;transform.transform.translation.x=2.;transform.transform.translation.y=3.
        transform.transform.rotation.z=math.sin(.7/2);transform.transform.rotation.w=math.cos(.7/2)
        broadcaster=StaticTransformBroadcaster(probe);broadcaster.sendTransform(transform);time.sleep(.5)
        for sign,speed,length in [(1,0.,1.),(1,.5,1.),(-1,.6,1.2)]:
            local=[[i*.1,sign*.1*(i*.1)**2] for i in range(31)]
            path=[[2+math.cos(.7)*x-math.sin(.7)*y,3+math.sin(.7)*x+math.cos(.7)*y] for x,y in local]
            options=dict(desired_speed_mps=.5) if a.settings else {}
            expected_options=dict(options)
            if client.measured_steer is not None:expected_options['measured_steer']=client.measured_steer
            cfg=Config(wheelbase=length);expected=expected_controller(State(speed_mps=speed),local,0.,cfg,**expected_options)
            acceleration,steer,diagnostic=client(State(2.,3.,.7,speed),path,0.,cfg,**options)
            checks.append(dict(case=f'rotated_{sign}_{speed}_{length}',passed=abs(acceleration-expected[0])<1e-12 and abs(steer-expected[1])<1e-12,
                acceleration=acceleration,steer=steer,expected_control=expected[:2],diagnostic=diagnostic))
        for value in (0,True,101):
            identity='invalid-speed-'+str(value)
            publisher.publish(String(data=json.dumps(dict(request,request_id=identity,desired_speed_mps=value,
                expires_monotonic_s=time.monotonic()+.08))))
            assert wait(lambda:identity in received)
            checks.append(dict(case=identity,passed=received[identity].get('error')=='MPC_INVALID_REQUEST'))
        if client.measured_steer is not None:
            client.measured_steer=None
            try:
                client(State(2.,3.,.7,.5),path,0.,Config(),desired_speed_mps=.5)
                checks.append(dict(case='missing_actual_steer',passed=False))
            except ValueError as error:checks.append(dict(case='missing_actual_steer',passed=str(error)=='MISSING_OR_INVALID_STEERING_FEEDBACK'))
            client.measured_steer=.05
        try:
            client(State(2.02,3.,.7,.5),path,0.,Config());checks.append(dict(case='pose_mismatch',passed=False))
        except ValueError as error:checks.append(dict(case='pose_mismatch',passed=str(error)=='TF_STATE_MISMATCH',error=str(error),diagnostic=getattr(error,'diagnostic',{})))
        for text in ('{broken','[]',json.dumps({'request_id':'invalid-probe'})):
            publisher.publish(String(data=text))
        expired=dict(request,request_id='expired-probe',expires_monotonic_s=time.monotonic()-1.)
        publisher.publish(String(data=json.dumps(expired)))
        assert wait(lambda:'invalid-probe' in received and 'expired-probe' in received)
        checks.append(dict(case='invalid_request',passed=received['invalid-probe']['error']=='MPC_INVALID_REQUEST'))
        checks.append(dict(case='expired',passed=received['expired-probe']['error']=='MPC_EXPIRED_REQUEST'))
        os.kill(process.pid,signal.SIGSTOP);paused=True
        try:
            client(State(2.,3.,.7,.5),path,0.,Config());checks.append(dict(case='paused_native',passed=False))
        except ValueError as error:checks.append(dict(case='paused_native',passed=str(error)=='MPC_TIMEOUT',error=str(error),diagnostic=getattr(error,'diagnostic',{})))
        finally:os.kill(process.pid,signal.SIGCONT);paused=False
        time.sleep(.15)
        acceleration,steer,diagnostic=client(State(2.,3.,.7,.5),path,0.,Config())
        checks.append(dict(case='after_late',passed=diagnostic.get('node_implementation')=='cpp',diagnostic=diagnostic))
        assert all(c['passed'] for c in checks),checks
    except Exception as error:report['exception']=repr(error)
    finally:
        if paused:os.kill(process.pid,signal.SIGCONT)
        stopped.set();thread.join(timeout=2);executor.remove_node(probe);executor.shutdown(timeout_sec=0)
        if client:client.destroy_node()
        probe.destroy_node();rclpy.try_shutdown()
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close()
        report.update(passed=not report.get('exception') and all(c['passed'] for c in checks) and process.returncode==0,
                      checks=checks,server_exit=process.returncode,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),scope='Actual ROS/TF/native service, synthetic pose; no physical motion')
        (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    raise SystemExit(0 if report['passed'] else 1)


if __name__=='__main__':main()
