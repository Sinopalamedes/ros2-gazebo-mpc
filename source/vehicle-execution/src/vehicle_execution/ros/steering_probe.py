"""独立开环测量：实际JointState与里程计；不调用MPC，不作为正常任务入口。"""
import json
import math
import os
from pathlib import Path
import time
import uuid
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

from vehicle_execution.observability.steering import SteeringFeedback


def run(output, speed):
    runtime = Path(os.environ['VEHICLE_RUNTIME_DIR'])
    cfg = json.loads((runtime/'control-config.json').read_text())
    if not 0 < speed <= cfg['max_speed']:
        raise ValueError('PROBE_SPEED_OUT_OF_BOUNDS')
    plugin = ET.parse(runtime/'vehicle.urdf').getroot().find("gazebo/plugin[@name='gz::sim::systems::AckermannSteering']")
    feedback = SteeringFeedback(cfg['wheelbase'], float(plugin.findtext('kingpin_width')))
    destination = Path(output)/uuid.uuid4().hex
    destination.mkdir(parents=True)
    rclpy.init()
    node = Node('steering_characterization')
    publisher = node.create_publisher(Twist, '/vehicle/cmd_vel', 10)
    rows, joints = [], []
    first, previous, steer = None, None, 0.0
    started = time.monotonic()
    phases = [(1,0,0,'static'),(5,speed,0,'straight'),(10,speed,.25,'left'),
              (14,speed,0,'center_left'),(19,speed,-.25,'right'),(23,speed,0,'center_right'),
              (27,0,0,'stop')]

    def joint(message):
        stamp=message.header.stamp
        sample=feedback.append(stamp.sec*1000000000+stamp.nanosec,message.name,message.position)
        if sample is not None: joints.append(sample)

    def odometry(message):
        nonlocal first, previous, steer
        stamp=message.header.stamp; ns=stamp.sec*1000000000+stamp.nanosec
        sim=ns*1e-9
        if first is None: first=sim
        elapsed=sim-first; dt=0 if previous is None else min(.1,sim-previous); previous=sim
        _, target_v, target_delta, phase=next((p for p in phases if elapsed<p[0]),phases[-1])
        steer+=max(-cfg['steer_rate']*dt,min(cfg['steer_rate']*dt,target_delta-steer))
        command=Twist();command.linear.x=float(target_v)
        command.angular.z=float(target_v*math.tan(steer)/cfg['wheelbase'])
        v=message.twist.twist.linear;q=message.pose.pose.orientation
        rows.append(dict(sim_time_s=sim,elapsed_s=elapsed,phase=phase,target_speed_mps=target_v,
            target_steer_rad=steer,command_yaw_rate_rad_s=command.angular.z,
            speed_mps=math.hypot(v.x,v.y),yaw_rate_rad_s=message.twist.twist.angular.z,
            yaw_rad=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
            steering_feedback=feedback.at(ns)))
        publisher.publish(command)

    subscriptions=[node.create_subscription(JointState,'/vehicle/joint_states',joint,qos_profile_sensor_data),
                   node.create_subscription(Odometry,'/vehicle/ground_truth',odometry,qos_profile_sensor_data)]
    done=False
    try:
        while time.monotonic()-started<90:
            rclpy.spin_once(node,timeout_sec=.05)
            if rows and rows[-1]['elapsed_s']>=27:
                done=True;break
    finally:
        publisher.publish(Twist())
        (destination/'trajectory.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
        (destination/'joint-states.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in joints))
        valid=[r for r in rows if r['steering_feedback']['valid']]
        report=dict(completed=done,stop_verified=bool(rows and rows[-1]['speed_mps']<.05),samples=len(rows),
            aligned_samples=len(valid),rejected_joints=feedback.rejected,config=cfg,probe_speed_mps=speed,
            runtime_dir=str(runtime),phase_definition=phases,measurement='actual_simulated_joint_positions')
        (destination/'report.json').write_text(json.dumps(report,indent=2))
        print('PROBE_DIR='+str(destination),flush=True)
        node.destroy_node();rclpy.shutdown()
    if not done or not report['stop_verified'] or len(valid)<.9*len(rows):raise SystemExit(1)
