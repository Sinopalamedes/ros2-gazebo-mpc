"""Independent-process ROS round trips with synthetic static TF; no actuator or Gazebo."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from vehicle_execution.control import Config,State
from vehicle_execution.ros.mpc_client import MpcClient
from analyze_request_trace import analyze
from audit_control_run import distribution


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--label',required=True)
    parser.add_argument('--transport',choices=['inherit','UDPv4'],required=True)
    parser.add_argument('--profile',choices=['four','five'],required=True);parser.add_argument('--count',type=int,default=500)
    a=parser.parse_args()
    if not 1<=a.count<=1000:parser.error('count must be 1..1000')
    root=Path(__file__).resolve().parents[1];out=root/'reports'/a.label;out.mkdir(exist_ok=False)
    env=os.environ.copy()
    for key in ('VEHICLE_MPC_NODE','VEHICLE_MPC_CORE','VEHICLE_CONTROLLER_CONFIG'):env.pop(key,None)
    env.update(VEHICLE_CONTROLLER='qp',VEHICLE_RUNTIME_DIR=str(out))
    if a.profile=='five':
        shutil.copy2(root/'configs/qp-actuator.json',out/'settings.json');env['VEHICLE_CONTROLLER_CONFIG']=str(out/'settings.json')
    if a.transport=='UDPv4':
        shutil.copy2(root/'configs/mpc-loopback-udp.xml',out/'mpc-transport.xml')
        subprocess.run([sys.executable,'scripts/cpp_manifest.py','--validate-profile',str(out/'mpc-transport.xml')],cwd=root,check=True)
        env.update(ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',FASTRTPS_DEFAULT_PROFILES_FILE=str(out/'mpc-transport.xml'))
    h=hashlib.sha256();package=root/'src/vehicle_execution'
    for f in sorted(package.rglob('*.py')):h.update(f.relative_to(package).as_posix().encode());h.update(f.read_bytes())
    (out/'plan.json').write_text(json.dumps(dict(count=a.count,period_s=.02,budget_s=.08,transport=a.transport,profile=a.profile,
                                               source_sha256=h.hexdigest(),scope='Synthetic-state independent-process ROS RPC, not closed-loop vehicle validation'),indent=2))
    log=(out/'server.log').open('w');server=subprocess.Popen([sys.executable,'-m','vehicle_execution.ros.mpc_node'],cwd=root,env=env,
        stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();probe=Node('python_transport_probe');executor=SingleThreadedExecutor();executor.add_node(probe)
    stopped=threading.Event();received=[];records=[];client=None;problem=None
    subscription=probe.create_subscription(String,'/vehicle/mpc/result',lambda message:received.append(json.loads(message.data)),10)
    publisher=probe.create_publisher(String,'/vehicle/mpc/request',10)
    transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='rear_axle'
    transform.header.stamp.sec=10;transform.transform.rotation.w=1.
    broadcaster=StaticTransformBroadcaster(probe);broadcaster.sendTransform(transform)
    def spin():
        while not stopped.is_set():executor.spin_once(timeout_sec=.02)
    thread=threading.Thread(target=spin,daemon=True);thread.start()
    try:
        client=MpcClient();client.stamp=10_000_000_000;client.measured_steer=0.
        deadline=time.monotonic()+5
        while publisher.get_subscription_count()==0 and time.monotonic()<deadline:time.sleep(.01)
        publisher.publish(String(data=json.dumps(dict(request_id='probe-ready'))))
        while not any(r.get('request_id')=='probe-ready' for r in received) and time.monotonic()<deadline:time.sleep(.01)
        assert any(r.get('request_id')=='probe-ready' and r.get('error')=='MPC_INVALID_REQUEST' for r in received),'READINESS_FAILED'
        # Remove the probe subscriber before measurement; the production MpcClient is the only result consumer.
        stopped.set();thread.join(timeout=2);executor.remove_node(probe);executor.shutdown(timeout_sec=0);probe.destroy_subscription(subscription)
        cfg=Config();state=State(speed_mps=.5);path=[[i*.1,.01*(i*.1)**2] for i in range(49)]
        previous=0.
        for index in range(a.count):
            started=time.monotonic()
            try:
                acceleration,previous,diagnostic=client(state,path,previous,cfg)
                records.append(dict(case=index,diagnostic=diagnostic))
            except ValueError as error:
                records.append(dict(case=index,error=str(error),diagnostic=getattr(error,'diagnostic',{})))
            if (index+1)%100==0:print(f'{a.profile}/{a.transport}: {index+1}/{a.count}',flush=True)
            time.sleep(max(0.,.02-(time.monotonic()-started)))
    except Exception as error:problem=repr(error)
    finally:
        stopped.set();thread.join(timeout=2)
        if client:client.destroy_node()
        if probe in executor.get_nodes():executor.remove_node(probe)
        executor.shutdown(timeout_sec=0);probe.destroy_node();rclpy.try_shutdown()
        if server.poll() is None:
            os.killpg(server.pid,signal.SIGTERM)
            try:server.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
        log.close();(out/'results.json').write_text(json.dumps(records,indent=2))
    timeline=analyze(records,out);(out/'timeline.json').write_text(json.dumps(timeline,indent=2))
    failures=[r for r in records if r.get('error')]
    result=dict(completed=len(records)==a.count,passed=len(records)==a.count and not failures and problem is None and server.returncode==0,
                requests=len(records),failures=failures,exception=problem,server_exit=server.returncode,
                round_trip=distribution([r['diagnostic']['control_round_trip_s'] for r in records]),trace_missing=timeline['missing_server_records'],trace_dropped=timeline['dropped'])
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':main()
