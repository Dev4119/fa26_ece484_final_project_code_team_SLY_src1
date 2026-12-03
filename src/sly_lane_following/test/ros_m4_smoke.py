"""Isolated Jazzy smoke test of the actual ROS callbacks; no connected vehicle."""
import json
import math
import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Header
from std_srvs.srv import SetBool
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from ackermann_msgs.msg import AckermannDrive, AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32

from sly_lane_following.m4_adapter import HighbayAdapter


def run(diagnostics):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','start_mode:=debug_straight',
                     '-p','dry_run:=false','-p','diagnostics:='+str(diagnostics).lower()])
    adapter = HighbayAdapter()
    probe = Node('simulation_probe')
    exec_ = SingleThreadedExecutor()
    exec_.add_node(adapter)
    exec_.add_node(probe)
    clock = probe.create_publisher(Clock, '/clock', 10)
    pubs = {name:probe.create_publisher(typ, topic, 10) for name,typ,topic in [
        ('cam',DiagnosticArray,'/sly/objects/observations'),('lane',DiagnosticArray,'/sly/lane/status'),
        ('path',Path,'/sly/lane/local_path'),('req',AckermannDriveStamped,'/sly/control/request'),
        ('odom',Odometry,'/odom'),('scan',PointCloud2,'/scan/points')]}
    acks=[]
    probe.create_subscription(AckermannDrive,'/ackermann_cmd',lambda m:acks.append((round(m.speed,4),round(m.steering_angle,4))),10)
    srv=probe.create_client(SetBool,'/sly/control/enable')

    def spin(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            exec_.spin_once(timeout_sec=.001)

    def step(n,x, speed, lane):
        t=Time(sec=2+n//10,nanosec=n%10*100000000)
        # Inputs are paired by source stamp; deliver path/status/command in changing order.
        origin=Header(stamp=t,frame_id='base_link')
        odom=Odometry(header=origin);odom.pose.pose.orientation.w=1.
        odom.pose.pose.position.x=x;odom.twist.twist.linear.x=speed
        pubs['odom'].publish(odom)
        ground=[(8.+i*.05,y,-1.9881) for i in range(5) for y in (-.8,-.4,0.,.4,.8)]
        pubs['scan'].publish(create_cloud_xyz32(Header(stamp=t,frame_id='velodyne_link'),ground))
        req=AckermannDriveStamped(header=Header(stamp=t, frame_id='front_optical'))
        path=Path(header=Header(stamp=t,frame_id='sly_rear_axle_ground'))
        if lane:
            req.drive.speed=.2
            req.drive.steering_angle=.10
            for px in (3.,4.,8.):
                p=PoseStamped();p.pose.position.x=px;path.poses.append(p)
        vision=DiagnosticStatus(name='sly/lane/vision',message='VISION_VALID_PIXELS_ONLY' if lane else 'NO_SUPPORTED_EGO_PAIR',
                                values=[KeyValue(key='observation_mode',value='dual' if lane else 'invalid')])
        metric=DiagnosticStatus(name='sly/lane/metric_path',message='MODEL_GROUND_PROJECTION' if lane else 'NO_RELIABLE_SINGLE_BOUNDARY')
        s=DiagnosticArray(header=req.header,status=[vision,metric])
        data=[('lane',s),('req',req),('path',path)]
        for name,msg in (data if n%2 else reversed(data)):
            pubs[name].publish(msg)
        pubs['cam'].publish(DiagnosticArray(header=origin))
        spin(.015)
        clock.publish(Clock(clock=t));spin(.015)
    try:
        spin(.4)
        # Start the simulation clock first, then prime the raw message streams.
        clock.publish(Clock(clock=Time(sec=2)));spin(.05)
        # Sim clock must be at sample time when validating the object frame.
        # Advance with inputs every 50ms so every callback sees a source age <50ms.
        def sample(n,x,v,valid):
            # Preserve the adapter's watchdog after the first two priming clocks.
            stamp=Time(sec=2+n//10,nanosec=n%10*100000000)
            clock.publish(Clock(clock=stamp));spin(.01)
            step(n,x,v,valid)
        sample(0,0.,0.,False);sample(1,0.,0.,False)
        assert srv.wait_for_service(timeout_sec=.5)
        pending=srv.call_async(SetBool.Request(data=True))
        exec_.spin_until_future_complete(pending,timeout_sec=1.)
        assert pending.result().success, pending.result().message
        states=[]
        for n in range(2,16):
            sample(n,(n-2)*.005,.05, n>=6)
            assert acks
            states.append((adapter.mission.state,*acks[-1]))
        assert any(row[0]=='DEBUG_STRAIGHT' for row in states)
        assert states[-1][0]=='LANE_TRACK' and max(v for v,d in acks)>0. and max(d for v,d in acks)>.09
        sample(16,.075,0.,False)
        assert not adapter.mission.armed and adapter.mission.reason=='LANE_STOP_REQUEST'
        return states
    finally:
        exec_.remove_node(probe);exec_.remove_node(adapter)
        probe.destroy_node();adapter.destroy_node();exec_.shutdown();rclpy.shutdown()


if __name__=='__main__':
    if os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DOMAIN_ID') != '202' or os.getenv('ROS_DISTRO') != 'jazzy':
        raise SystemExit('Run on isolated localhost in Jazzy ROS_DOMAIN_ID=202')
    off=run(False);on=run(True)
    assert off==on,(off,on)
    print(json.dumps({'result':'MATCH','columns':['state','ackermann_speed_mps','ackermann_steering_rad'],'sequence':on}))
