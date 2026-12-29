"""Read-only CARLA telemetry consumer for RViz2 and PlotJuggler."""
import argparse
import copy
import json
import math
from pathlib import Path as FilePath
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from vehicle_execution.observability.carla_telemetry import JsonTail, TelemetryState
from vehicle_execution.ros.messages import latched_qos, reference_message
from vehicle_execution.control.metrics import project_path


SIGNALS = ('cross_track_error_m','heading_error_rad','speed_mps','target_speed_mps',
           'speed_error_mps','acceleration_command_mps2','acceleration_measured_mps2',
           'steer_command_rad','measured_front_wheel_mean_rad','throttle','brake','solve_ms',
           'remaining_distance_m','sim_time_s','frame','cross_track_rms_m','cross_track_max_m')


def stamp(seconds):
    ns=round(seconds*1e9)
    return Time(sec=ns//1000000000,nanosec=ns%1000000000)


class CarlaDiagnostics(Node):
    def __init__(self, stream):
        super().__init__('p1_carla_diagnostics')
        self.reader=JsonTail(stream)
        self.state=TelemetryState()
        self.actual=Path()
        self.reference_pub=self.create_publisher(Path,'/vehicle/reference_path',latched_qos())
        self.actual_pub=self.create_publisher(Path,'/vehicle/actual_path',latched_qos())
        self.pose_pub=self.create_publisher(Odometry,'/vehicle/ground_truth',10)
        self.markers={name:self.create_publisher(Marker,'/vehicle/'+name,latched_qos())
                      for name in ('body_marker','goal_marker','tracking_error','status_marker')}
        self.diagnostics={name:self.create_publisher(Float64,'/p1/diagnostics/'+name,10)
                          for name in SIGNALS}
        self.live_pub=self.create_publisher(Float64,'/p1/diagnostics/live',10)
        self.status_pub=self.create_publisher(String,'/p1/observation_status',latched_qos())
        self.clock_pub=self.create_publisher(Clock,'/clock',10)
        self.tf=TransformBroadcaster(self)
        self.last_received=None
        self.rejected=0
        self.total_squared=0.
        self.maximum=0.
        self.samples=0
        self.timer=self.create_timer(.02,self.poll)
        self.status_timer=self.create_timer(.25,self.publish_status)

    def poll(self):
        try:
            packets=self.reader.poll()
        except OSError as exc:
            self.get_logger().warning('Telemetry read failed: '+str(exc))
            return
        for event in packets:
            try:
                kind=self.state.accept(event)
                if kind=='reference':
                    self.actual=Path()
                    self.actual.header.frame_id='world'
                    self.samples=0
                    self.total_squared=self.maximum=0.
                    self.last_received=None
                    self.reference_pub.publish(reference_message(event['points'],stamp(0.)))
                    self.actual_pub.publish(self.actual)
                elif kind=='sample':
                    self.last_received=time.monotonic()
                    self.publish_sample(event)
                self.publish_status()
            except (ValueError,KeyError,TypeError) as exc:
                self.rejected+=1
                self.get_logger().warning('Rejected telemetry: '+str(exc))

    def marker(self,name,kind,when):
        marker=Marker()
        marker.header.frame_id='world'
        marker.header.stamp=when
        marker.ns=name
        marker.id=0
        marker.type=kind
        marker.action=Marker.ADD
        marker.pose.orientation.w=1.
        marker.color.a=1.
        return marker

    def publish_sample(self,event):
        data=event['state']
        when=stamp(event['sim_time_s'])
        self.clock_pub.publish(Clock(clock=when))
        pose=PoseStamped()
        pose.header.frame_id='world'
        pose.header.stamp=when
        pose.pose.position.x=float(data['x_m'])
        pose.pose.position.y=float(data['y_m'])
        pose.pose.orientation.z=math.sin(data['yaw_rad']/2)
        pose.pose.orientation.w=math.cos(data['yaw_rad']/2)
        self.actual.header=copy.deepcopy(pose.header)
        self.actual.poses.append(pose)
        self.actual.poses=self.actual.poses[-10000:]
        self.actual_pub.publish(self.actual)
        odometry=Odometry()
        odometry.header=copy.deepcopy(pose.header)
        odometry.child_frame_id='rear_axle'
        odometry.pose.pose=copy.deepcopy(pose.pose)
        odometry.twist.twist.linear.x=float(data['speed_mps'])
        self.pose_pub.publish(odometry)
        transform=TransformStamped()
        transform.header=copy.deepcopy(pose.header)
        transform.child_frame_id='rear_axle'
        transform.transform.translation.x=pose.pose.position.x
        transform.transform.translation.y=pose.pose.position.y
        transform.transform.rotation=copy.deepcopy(pose.pose.orientation)
        self.tf.sendTransform(transform)
        body=self.state.reference.get('body',{})
        marker=self.marker('body',Marker.CUBE,when)
        marker.pose=copy.deepcopy(pose.pose)
        offset=body.get('center_offset_m',0.)
        marker.pose.position.x+=offset*math.cos(data['yaw_rad'])
        marker.pose.position.y+=offset*math.sin(data['yaw_rad'])
        marker.pose.position.z=.4
        marker.scale.x=float(body.get('length_m',4.5))
        marker.scale.y=float(body.get('width_m',1.8))
        marker.scale.z=.8
        marker.color.r,marker.color.g,marker.color.b=.9,.7,.15
        self.markers['body_marker'].publish(marker)
        points=self.state.reference['points']
        goal=self.marker('goal',Marker.SPHERE,when)
        goal.pose.position.x,goal.pose.position.y=map(float,points[-1])
        goal.scale.x=goal.scale.y=goal.scale.z=.3
        goal.color.r,goal.color.g=1.,.4
        self.markers['goal_marker'].publish(goal)
        station,gap,heading=project_path(data['x_m'],data['y_m'],points)
        remaining=station
        projected=points[-1]
        for first,last in zip(points,points[1:]):
            length=math.dist(first,last)
            if length and remaining<=length:
                projected=[first[k]+(last[k]-first[k])*remaining/length for k in (0,1)]
                break
            remaining-=length
        error=self.marker('error',Marker.LINE_LIST,when)
        error.scale.x=.05
        error.color.r=1.
        error.points=[Point(x=float(data['x_m']),y=float(data['y_m']),z=.15),
                      Point(x=float(projected[0]),y=float(projected[1]),z=.15)]
        self.markers['tracking_error'].publish(error)
        self.samples+=1
        self.total_squared+=gap*gap
        self.maximum=max(self.maximum,gap)
        values=dict(event.get('diagnostics',{}),cross_track_rms_m=math.sqrt(self.total_squared/self.samples),
                    cross_track_max_m=self.maximum)
        for name,publisher in self.diagnostics.items():
            value=values.get(name)
            if isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value):
                publisher.publish(Float64(data=float(value)))

    def publish_status(self):
        event=self.state.latest
        age=time.monotonic()-self.last_received if self.last_received is not None else None
        live=self.state.terminal is None and age is not None and age<1.
        status='waiting'
        if self.state.terminal is not None:status='final_'+self.state.terminal.get('status','unknown')
        elif event is not None:status='live' if live else 'stale'
        self.live_pub.publish(Float64(data=float(live)))
        metadata=dict(status=status,live=live,last_frame=self.state.last_frame,
                      rejected=self.rejected+self.reader.rejected,
                      run_id=self.state.reference.get('run_id') if self.state.reference else None)
        self.status_pub.publish(String(data=json.dumps(metadata)))
        if event is not None:
            marker=self.marker('status',Marker.TEXT_VIEW_FACING,stamp(event['sim_time_s']))
            marker.pose.position.x=float(event['state']['x_m'])
            marker.pose.position.y=float(event['state']['y_m'])
            marker.pose.position.z=2.
            marker.scale.z=.35
            marker.color.r,marker.color.g,marker.color.b=(.3,1.,.5) if live else (1.,.7,.2)
            marker.text='%s | frame %s\nv %.3f m/s | CTE %.2f cm\nRMS %.2f cm | max %.2f cm' % (
                status,event['frame'],event['state']['speed_mps'],
                event.get('cross_track_error_m',0.)*100,
                math.sqrt(self.total_squared/max(1,self.samples))*100,self.maximum*100)
            self.markers['status_marker'].publish(marker)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stream',type=FilePath,required=True)
    args=parser.parse_args()
    rclpy.init()
    node=CarlaDiagnostics(args.stream)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
