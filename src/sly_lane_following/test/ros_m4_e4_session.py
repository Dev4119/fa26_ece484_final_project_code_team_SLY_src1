"""Humble integration with generated PACMod messages, fake sensor streams and a real rosbag.

Run in a localhost-only, network-isolated test container with no CAN devices.
The fixture substitutes perception and vehicle feedback; the mission, adapter,
session watchdog, ROS services and recorder are production code.
"""
import json
import math
import os
import pty
import signal
from pathlib import Path
import subprocess
import sys
import time

if os.environ.get('ROS_DISTRO')!='humble' or os.environ.get('ROS_DOMAIN_ID')!='96' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
    raise RuntimeError('Requires isolated Humble domain 96 on localhost')

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from geometry_msgs.msg import PoseStamped
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path as RosPath
from sensor_msgs.msg import CameraInfo,Image,Joy
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header,String
from std_srvs.srv import SetBool
from pacmod2_msgs.msg import (VehicleSpeedRpt,GlobalRpt,SystemRptFloat,SystemRptInt,
    GlobalCmd,SystemCmdFloat,SystemCmdInt,PositionWithSpeed)
import numpy as np
from sly_lane_following.stop_range import _MOUNTS

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
from e4_session import Session

def fixture(out,fault):
    rclpy.init()
    n=Node('e4_mock_io')
    def pub(message,topic):
        return n.create_publisher(message,topic,10)
    lane=pub(DiagnosticArray,'/sly/lane/status');objects=pub(DiagnosticArray,'/sly/objects/observations')
    path=pub(RosPath,'/sly/lane/local_path');req=pub(AckermannDriveStamped,'/sly/control/request')
    info=pub(CameraInfo,'/oak/rgb/camera_info');image=pub(Image,'/oak/rgb/image_raw')
    keyboard=fault in ('key_release','key_kill')
    terminal=fault.startswith('terminal_')
    joy=None if terminal or keyboard or fault=='observe' else pub(Joy,'/joy')
    cloud_pub=pub(PointCloud2,'/ouster/points')
    models=n.create_publisher(String,'/sly/objects/model_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    identity=json.loads((out/'model_manifest.json').read_text())['identity']
    models.publish(String(data=json.dumps(dict(ready=True,**identity))))
    clock=n.get_clock()
    seen=dict(enabled=False,gear=2,brake=0.,throttle=0.,requested=False,moving=False,handback=False,
              allow=False,first_hold=None,resumed=None,actual_v=0.,travel=0.,max_throttle=0.,
              pre_enable_actuator_count=0,cmd_hold_brake=False,hold_s=None,holds=[],fault_at=None,override_release=None,
              post_override_commands=0,completed_after_fault=False)
    statuses=[]
    state={}
    global_pub=pub(GlobalRpt,'/pacmod/global_rpt');speed_pub=pub(VehicleSpeedRpt,'/pacmod/vehicle_speed_rpt')
    steer_pub=pub(SystemRptFloat,'/pacmod/steering_rpt');brake_pub=pub(SystemRptFloat,'/pacmod/brake_rpt')
    shift_pub=pub(SystemRptInt,'/pacmod/shift_rpt')
    n.create_subscription(Header,'/sly/session/recording',lambda m:seen.update(allow=True),10)
    def status(m):
        if not m.status:return
        state.update({v.key:v.value for v in m.status[0].values})
        now=time.monotonic()
        s=state['state']
        if statuses and s==statuses[-1]:
            return
        statuses.append(s)
        if s=='STOP_HOLD':
            seen['first_hold']=now
        if s=='RESUME' and seen['first_hold']:
            seen['resumed']=now
            seen['hold_s']=now-seen['first_hold']
            seen['holds'].append(seen['hold_s'])
    n.create_subscription(DiagnosticArray,'/sly/control/status',status,10)
    def actuate(k,val):
        if not seen['requested']:
            seen['pre_enable_actuator_count']+=1
        if k=='enabled' and val is False and fault=='override' and seen['fault_at'] and seen['override_release'] is None:
            seen['override_release']=time.monotonic()
        if seen['override_release'] and time.monotonic()-seen['override_release']>.12 and k in ('throttle','brake','gear','steer'):
            seen['post_override_commands']+=1
        seen[k]=val
        if k=='throttle':seen['max_throttle']=max(seen['max_throttle'],val)
        if k=='brake' and state.get('state')=='STOP_HOLD' and val==.7 and seen['enabled'] and seen['gear']==3:
            seen['cmd_hold_brake']=True
    cmd_specs=[('enabled',GlobalCmd,'global_cmd','enable'),('throttle',SystemCmdFloat,'accel_cmd','command'),
               ('brake',SystemCmdFloat,'brake_cmd','command'),('gear',SystemCmdInt,'shift_cmd','command')]
    for k,typ,topic,field in cmd_specs:
        n.create_subscription(typ,'/pacmod/'+topic,lambda m,k=k,field=field:actuate(k,getattr(m,field)),10)
    n.create_subscription(PositionWithSpeed,'/pacmod/steering_cmd',lambda m:actuate('steer',m.angular_position),10)
    srv=n.create_client(SetBool,'/sly/control/enable')
    mount=_MOUNTS['e4'][2]
    ground=np.asarray([(x,y,-.268) for x in range(3,16) for y in np.linspace(-6.,6.,25)])
    scan=((ground-mount[:3,3])@mount[:3,:3]).astype('float32')
    points=create_cloud_xyz32(Header(frame_id='os_lidar'),scan)
    pic=Image(height=96,width=128,encoding='bgr8',step=384,data=bytes(96*384))
    future=None
    last=time.monotonic()
    deadline=last+95.
    last_pub=-math.inf
    key_pid=None
    key_start=None
    initial_rejected=False
    while time.monotonic()<deadline and rclpy.ok():
        rclpy.spin_once(n,timeout_sec=.003)
        now=time.monotonic()
        if now-last_pub<.058: continue
        last_pub=now
        dt=now-last;last=now
        stamp=clock.now().to_msg()
        h=Header(stamp=stamp,frame_id='oak_rgb_camera_optical_frame')
        points.header.stamp=stamp;cloud_pub.publish(points)
        pic.header=h;image.publish(pic);info.publish(CameraInfo(header=h,height=96,width=128))
        seen['actual_v']=(float(state.get('speed',0)) if seen['gear']==3 and seen['enabled']
                          and seen['brake']<.6 else 0.)
        seen['travel']+=dt*seen['actual_v']
        sp=VehicleSpeedRpt();sp.header.stamp=stamp;sp.vehicle_speed=seen['actual_v'];sp.vehicle_speed_valid=True
        if seen['fault_at'] is None and ((len(seen['holds'])>=2 and now-seen['resumed']>.7) if fault=='deadman' else (seen['actual_v']>.05 and seen['travel']>.08)):
            seen['fault_at']=now
        elapsed=now-seen['fault_at'] if seen['fault_at'] is not None else -1.
        if fault!='feedback' or elapsed<0 or elapsed>1.2:
            speed_pub.publish(sp)
        g=GlobalRpt();g.header.stamp=stamp;g.enabled=seen['enabled'];g.override_active=(fault=='override' and 0<=elapsed<1.)
        global_pub.publish(g)
        for target,val in ((brake_pub,seen['brake']),(steer_pub,0.)):
            msg=SystemRptFloat();msg.header.stamp=stamp;msg.output=val;target.publish(msg)
        gear=SystemRptInt();gear.header.stamp=stamp;gear.output=seen['gear'];shift_pub.publish(gear)
        # Exercise the field deadman after the scheduled traffic hold and automatic release.
        released=fault=='deadman' and elapsed>=0
        if joy:
            joy.publish(Joy(header=h,buttons=[0,0,0,0,int(not released)]))
        rp=RosPath(header=Header(stamp=stamp,frame_id='sly_rear_axle_ground'))
        for x in (3.,4.,8.,10.):
            gp=PoseStamped();gp.pose.position.x=x;rp.poses.append(gp)
        path.publish(rp)
        v=DiagnosticStatus(name='sly/lane/vision',message='VISION_VALID_PIXELS_ONLY',
                           values=[KeyValue(key='observation_mode',value='dual')])
        metric=DiagnosticStatus(name='sly/lane/metric_path',message='MODEL_GROUND_PROJECTION')
        lane.publish(DiagnosticArray(header=h,status=[v,metric]))
        cmd=AckermannDriveStamped(header=h);cmd.drive.speed=.2;cmd.drive.steering_angle=.04;req.publish(cmd)
        box=[]
        # A measured-speed arc coordinate wraps around the mock's short test circuit.
        # Same portable face re-enters view on lap two; no lap index is sent to the adapter.
        progress=seen['travel']%6.
        if seen['requested'] and .05<progress<.65 and fault=='deadman':
            d=dict(valid='true',forward_m=str(3.5-progress),lateral_m='-2.05',
                   range_scan_stamp_ns=str(stamp.sec*10**9+stamp.nanosec))
            box=[DiagnosticStatus(name='stop sign',values=[KeyValue(key=k,value=v) for k,v in d.items()])]
        objects.publish(DiagnosticArray(header=h,status=box))
        if terminal and seen['allow'] and srv.service_is_ready():
            if not initial_rejected:
                if future is None:
                    future=srv.call_async(SetBool.Request(data=True))
                if future.done():
                    assert not future.result().success and future.result().message=='USE_LOCAL_TERMINAL_ENABLE'
                    initial_rejected=True
            elif key_pid is None:
                seen['requested']=True
                key_pid,key_fd=pty.fork()
                if not key_pid:
                    os.execv(sys.executable,[sys.executable,'-m','sly_lane_following.terminal_permit'])
            elif key_pid>0 and seen['fault_at']:
                sig={'terminal_ctrl_c':signal.SIGINT,'terminal_kill':signal.SIGKILL,'terminal_stall':signal.SIGSTOP}[fault]
                os.kill(key_pid,sig)
                if sig==signal.SIGSTOP:
                    stopped_child=key_pid
                key_pid=-1
        elif keyboard and seen['allow']:
            if not initial_rejected and srv.service_is_ready():
                if future is None:
                    future=srv.call_async(SetBool.Request(data=True))
                if future.done():
                    assert not future.result().success, 'armed without keyboard'
                    initial_rejected=future.result().message=='KEYBOARD_PERMISSION_LOST'
                    future=None
            elif initial_rejected and key_pid is None:
                key_pid,key_fd=pty.fork()
                if not key_pid:
                    os.execv(sys.executable,[sys.executable,str(ROOT/'scripts/e4_keyboard.py')])
                key_start=now
            elif key_pid and not seen['fault_at']:
                if now-key_start>1.5:
                    seen['requested']=True
                    os.write(key_fd,b' ')
            elif key_pid is not None and key_pid>0 and fault=='key_kill':
                os.kill(key_pid,signal.SIGKILL)
                key_pid=-1
        elif fault=='observe' and seen['allow'] and srv.service_is_ready():
            assert not any(n.count_publishers('/pacmod/'+k+'_cmd') for k in ('accel','brake','steering','shift','global'))
            if future is None:
                future=srv.call_async(SetBool.Request(data=True))
            elif future.done() and not seen['requested']:
                assert not future.result().success and future.result().message=='OBSERVE_ONLY_OR_COMPETING'
                seen['requested']=True
                seen['fault_at']=now
                future=srv.call_async(SetBool.Request(data=False))
        elif not (keyboard or terminal) and fault!='observe':
            if seen['allow'] and not seen['requested'] and srv.service_is_ready():
                seen['requested']=True
                future=srv.call_async(SetBool.Request(data=True))
            if future and future.done() and not future.result().success:
                seen['requested']=False;future=None
        parked=not seen['enabled'] and (seen['gear']==2 or fault=='override')
        if seen['fault_at'] and elapsed>1.5 and parked and state.get('state')=='STOPPED':
            seen['handback']=True
            break
    seen['states']=statuses
    seen['final_reason']=state.get('reason')
    fault_ok={'deadman':seen['final_reason']=='DEADMAN_RELEASED' and len(seen['holds'])==2 and
                         min(seen['holds'],default=0)>=1.95 and seen['cmd_hold_brake'],
              'override':seen['final_reason']=='MANUAL_OVERRIDE' and seen['override_release'] is not None and
                          seen['post_override_commands']==0,
              'feedback':seen['final_reason'] in ('STALE_VEHICLE_SPEED','STALE_ODOMETRY')}
    if terminal:
        expected='OPERATOR_STOP' if fault=='terminal_ctrl_c' else 'TERMINAL_LOST'
        fault_ok[fault]=initial_rejected and seen['final_reason']==expected
        if fault=='terminal_stall' and key_pid==-1:
            os.kill(stopped_child,signal.SIGKILL)
        if key_pid is not None:
            os.close(key_fd)
    fault_ok['observe']=seen['max_throttle']==0 and seen['final_reason']=='OPERATOR_STOP'
    if keyboard:
        fault_ok[fault]=initial_rejected and seen['final_reason']=='KEYBOARD_PERMISSION_LOST'
        if key_start:
            os.close(key_fd)
    seen['passed']=bool(seen['handback'] and fault_ok[fault] and seen['pre_enable_actuator_count']==0 and (fault=='observe' or seen['max_throttle']>0))
    (out/'fixture_result.json').write_text(json.dumps(seen,indent=2))
    if seen['passed']:
        # Production drivers remain alive while the supervisor captures post-fault logs.
        try:
            while rclpy.ok():rclpy.spin_once(n,timeout_sec=.1)
        except KeyboardInterrupt:
            pass
    n.destroy_node();rclpy.try_shutdown()
    if not seen['passed']:raise SystemExit(1)


def run(out,fault):
    out.mkdir(parents=True)
    rclpy.init()
    s=Session(out,split_bytes=256*1024,permit='keyboard' if fault.startswith('key_') else ('terminal' if fault.startswith('terminal_') else 'joy'),observe=fault=='observe')
    try:
        s.start(lambda _:dict(mock_streams=[sys.executable,__file__,'fixture',str(out),fault]))
        for key in ('road_user_sha256','road_user_metadata_sha256','road_user_roi_sha256'):
            wrong=dict(s.expected_models,ready=True)
            wrong[key]='0'*64
            s.on_models(String(data=json.dumps(wrong)))
            assert not s.model_ready, key
        s.monitor()
    finally:
        s.shutdown();s.destroy_node();rclpy.try_shutdown()
    import yaml
    bag=yaml.safe_load((out/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts={row['topic_metadata']['name']:row['message_count'] for row in bag['topics_with_message_count']}
    assert len(bag['relative_file_paths'])>1,bag
    for t in ('/pacmod/global_rpt','/sly/objects/observations','/sly/control/status','/oak/rgb/image_raw','/ouster/points'):
        assert counts.get(t,0)>0,t
    if fault=='observe':
        assert not counts.get('/joy',0) and not counts.get('/pacmod/brake_cmd',0)
    else:
        assert counts.get('/pacmod/brake_cmd',0)>0
    if fault.startswith('terminal_'):
        assert not counts.get('/joy',0) and not counts.get('/sly/operator/key_permission',0)
    if fault.startswith('key_'):
        assert counts.get('/joy',0)==0 and counts.get('/sly/operator/key_permission',0)>0,counts
    fixture_result=json.loads((out/'fixture_result.json').read_text())
    assert fixture_result['passed'],fixture_result
    result=dict(passed=True,domain=96,split_bytes=256*1024,fragments=len(bag['relative_file_paths']),
                message_counts=counts,fixture=fixture_result,scope='Humble ROS/PACMod mock, no physical I/O')
    (out/'acceptance.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    (fixture if sys.argv[1]=='fixture' else run)(Path(sys.argv[2]),sys.argv[3] if len(sys.argv)>3 else 'deadman')
