"""Launch, record and score ONE fresh Highbay-only run, in an isolated ROS domain."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool
from m4_highbay_world import build

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT/'src/sly_lane_following'
BASE = Path('/workspace/gem_simulator/gem_gazebo/worlds/highbay_testbed.world')


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


class Observer(Node):
    def __init__(self, out, relay_odometry=False, record_views=True):
        super().__init__('milestone4_trial_recorder')
        self.out=out
        self.odom_relay = self.create_publisher(Odometry, '/sly/m4/test_odom', 10) if relay_odometry else None
        self.odom_relay_active = True
        self.bridge=CvBridge()
        self.info={}
        self.frames={}
        self.writers={}
        self.last_slot={}
        self.start=None
        self.odom=None
        self.odom_stamp=None
        self.lane=''
        self.events=[]
        self.objects=[]
        self.object_stream=(out/'objects.jsonl').open('w',buffering=1)
        self.rows=[]
        self.active=False
        self.last_state=None
        self.stream=(out/'telemetry.jsonl').open('w',buffering=1)
        for key,topic in [('first_person','/sly/objects/debug_image'),
                          ('third_person','/sly/m4/overview')]:
            if record_views:
                self.create_subscription(Image,topic,lambda m,k=key:self.image(k,m),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.pose,qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray,'/sly/control/status',self.control,10)
        self.create_subscription(DiagnosticArray,'/sly/lane/status',self.lane_update,10)
        self.create_subscription(DiagnosticArray,'/sly/objects/observations',self.seen,10)
        self.client=self.create_client(SetBool,'/sly/control/enable')

    def pose(self,m):
        if self.odom_relay is not None and self.odom_relay_active:
            self.odom_relay.publish(m)
        self.odom_stamp=seconds(m.header)
        p=m.pose.pose.position
        q=m.pose.pose.orientation
        self.odom=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                   m.twist.twist.linear.x)

    def lane_update(self,m):
        self.lane=' / '.join(s.message for s in m.status)

    def seen(self,m):
        for s in m.status:
            row = dict(t=seconds(m.header), name=s.name, **{v.key:v.value for v in s.values})
            self.objects.append(row)
            self.object_stream.write(json.dumps(row)+'\n')

    def control(self,m):
        for s in m.status:
            if s.name!='sly/control':continue
            self.info={v.key:v.value for v in s.values}
            self.info['stamp']=seconds(m.header)
        if self.active and self.odom:
            x,y,yaw,v=self.odom
            # Truth for scoring only. This experiment stays on Highbay's y=0 straight.
            row=dict(self.info,x=x,y=y,yaw=yaw,measured=v,odom_stamp=self.odom_stamp,lane=self.lane)
            self.rows.append(row)
            self.stream.write(json.dumps(row)+'\n')
            if row['state']!=self.last_state:
                self.events.append(row)
                print('TRANSITION',row['state'],row['reason'],round(x,2),self.lane,flush=True)
                self.last_state=row['state']

    def image(self,key,m):
        stamp=seconds(m.header)
        if not self.active and key in self.frames:
            return
        slot=int((stamp-self.start)*8) if self.start is not None else 0
        if self.active and slot<=self.last_slot.get(key,-1):
            return
        im=self.bridge.imgmsg_to_cv2(m,'bgr8').copy()
        if key not in self.frames:
            cv2.imwrite(str(self.out/(key+'_start.jpg')),im)
        self.frames[key]=stamp
        if not self.active:return
        h,w=im.shape[:2]
        if key not in self.writers:
            writer=cv2.VideoWriter(str(self.out/(key+'.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),8,(w,h))
            if not writer.isOpened():raise RuntimeError('video writer '+key)
            self.writers[key]=writer
        cv2.rectangle(im,(0,0),(w,35),(20,20,20),-1)
        text=f"{key}  {stamp-self.start:.1f}s   {self.info.get('state','')}   {self.info.get('reason','')}"
        cv2.putText(im,text,(6,23),0,.48,(230,240,230),1,cv2.LINE_AA)
        for _ in range(slot-self.last_slot.get(key,-1)):
            self.writers[key].write(im)
        self.last_slot[key]=slot

    def pump(self,duration):
        end=time.monotonic()+duration
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.02)

    def enable(self,enabled):
        req=SetBool.Request(data=enabled)
        fut=self.client.call_async(req)
        rclpy.spin_until_future_complete(self,fut,timeout_sec=2.)
        return fut.result() if fut.done() else None

    def close(self):
        self.stream.close()
        for w in self.writers.values():w.release()
        self.object_stream.close()
        (self.out/'transitions.json').write_text(json.dumps(self.events,indent=2))


def stop_detached_server(world, partition):
    """Collect only a detached gz server from this exact fixture and partition."""
    world_arg = os.fsencode(str(world.resolve()))
    tag = os.fsencode("GZ_PARTITION=" + partition)
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            args = (proc / "cmdline").read_bytes().split(b"\x00")
            # gz sim sometimes rewrites argv into a single process title.
            if not (world_arg in args or (args[0].startswith(b"gz sim ") and
                                          args[0].endswith(b" " + world_arg))):
                continue
            if tag not in (proc / "environ").read_bytes().split(b"\x00"):
                continue
            pidfd = os.pidfd_open(int(proc.name))
            try:
                signal.pidfd_send_signal(pidfd, signal.SIGTERM)
                import select
                if not select.select([pidfd], [], [], 2)[0]:
                    signal.pidfd_send_signal(pidfd, signal.SIGKILL)
            finally:
                os.close(pidfd)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue


def main():
    p=argparse.ArgumentParser()
    p.add_argument('case',choices=['stop','blank','blocked','feedback','adjacent','no_sign','wait'])
    p.add_argument('out',type=Path)
    p.add_argument('--diagnostics',action=argparse.BooleanOptionalAction,default=True)
    p.add_argument('--feedback-source',choices=['objects','odom'],default='objects')
    a=p.parse_args()
    relay_odometry = a.case=='feedback' and a.feedback_source=='odom'
    if a.case!='feedback' and a.feedback_source!='objects':
        p.error('--feedback-source applies to feedback trials')
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID','0')=='0':
        raise SystemExit('This trial requires an isolated localhost ROS domain.')
    out=a.out.resolve()
    out.mkdir(exist_ok=False,parents=True)
    # Each fixture owns its Gazebo transport endpoints even after an interrupted run.
    os.environ['GZ_PARTITION']='sly_m4_' + str(os.getpid()) + '_' + out.name
    build(out,'stop' if a.case=='wait' else a.case,BASE)
    procs={}
    logs=[]
    def launch(key,cmd):
        log=(out/(key+'.log')).open('w');logs.append(log)
        procs[key]=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,cwd=ROOT)
    def finish(sig,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,finish)
    rclpy.init(args=[])
    observer=Observer(out,relay_odometry)
    result=dict(case=a.case, passed=False, reason='INCOMPLETE')
    try:
        launch('gazebo',['ros2','launch',str(PACKAGE/'launch/sim.launch.py'),
                          'world:='+str(out/'highbay_m4.sdf'),'x:=-38'])
        launch('overview',['ros2','run','ros_gz_image','image_bridge','/sly/m4/overview'])
        def node(key,module,args):
            cmd=[sys.executable,'-m','sly_lane_following.'+module,'--ros-args','-p','use_sim_time:=true']
            for k,v in args.items():cmd+=['-p',k+':='+str(v)]
            if key=='adapter' and relay_odometry:
                cmd+=['-r','/odom:=/sly/m4/test_odom']
            if key=='lane' and a.case in ('stop','adjacent'):
                cmd+=['-p','trace_path:='+str(out/'lane_trace.jsonl')]
            launch(key,cmd)
        node('lane','node',dict(config=PACKAGE/'config/highbay_enet.yaml',
            control_config=PACKAGE/'config/sim_pure_pursuit.yaml',image_topic='/camera/image_raw',
            camera_info_topic='/camera/camera_info',reliable_input='true'))
        node('objects','m4_objects',dict(platform='sim',device='cuda',weights=ROOT/'results/milestone4_stop_sign/models/yolo11n.pt'))
        node('adapter','m4_adapter',dict(dry_run='false',start_mode='wait_lane' if a.case=='wait' else 'debug_straight',
                                         diagnostics=str(a.diagnostics).lower()))
        deadline=time.monotonic()+100
        last=None
        while time.monotonic()<deadline:
            observer.pump(.3)
            if any(proc.poll() is not None for proc in procs.values()):
                raise RuntimeError('A required process exited: '+str({k:v.poll() for k,v in procs.items()}))
            if not observer.odom or not observer.lane or len(observer.frames)<2 or not observer.client.service_is_ready():continue
            reply=observer.enable(True)
            if reply and reply.message!=last:
                last=reply.message
                print('ENABLE',last,observer.info,observer.odom,flush=True)
            if reply and reply.success:break
        else:
            raise RuntimeError(f'Startup timed out: {last}, {observer.info}, lane={observer.lane}, views={observer.frames}')
        observer.start=observer.info['stamp'];observer.active=True
        first_stop=None
        deadline=time.monotonic()+440
        when_resumed=None
        injected=False
        while time.monotonic()<deadline:
            observer.pump(.1)
            r=observer.info
            x=observer.odom[0]
            t=r['stamp']-observer.start
            if a.case=='wait' and t>=2.2:
                rows=observer.rows
                result.update(passed=all(abs(v['measured'])<.02 and abs(v['x']+38)<.02 for v in rows)
                              and rows[-1]['state']=='WAIT_LANE' and not any(v['handoff']=='True' for v in rows),
                              reason='WAIT_LANE_STATIONARY', observation_s=t)
                break
            if a.case=='feedback' and x>-37.4 and not injected:
                # The scorer continues receiving actual odometry through either injected fault.
                if relay_odometry:
                    observer.odom_relay_active=False
                else:
                    os.killpg(procs['objects'].pid, signal.SIGINT)
                injected=True
                result['feedback_source']=a.feedback_source
            if r['state']=='STOPPED':
                if first_stop is None:first_stop=t
                if t-first_stop>=1. and abs(observer.odom[3])<.05:
                    reason=r['reason']
                    result.update(reason=reason,x=x,travel=float(r['travel_m']))
                    if a.case=='blank':result['passed']=19.4<=x+38<=20.02 and 'LIMIT' in reason
                    elif a.case=='blocked':result['passed']=0<x+38<5.2-1.442 and ('BLOCK' in reason or 'SPACE' in reason)
                    elif a.case=='feedback':result['passed']=injected and reason==('STALE_ODOMETRY' if relay_odometry else 'STALE_OBJECTS')
                    break
            if a.case=='stop' and when_resumed is None and int(r['resume_count']):
                when_resumed=next((row['x'] for row in observer.rows if int(row['resume_count'])),None)
            archived_x=observer.rows[-1]['x'] if observer.rows else x
            if a.case=='stop' and when_resumed is not None and archived_x>=when_resumed+3.05:
                hold=[v for v in observer.rows if v['state']=='STOP_HOLD' and abs(v['measured'])<.05]
                clearances=[-17.-v['x']-1.442002*math.cos(v['yaw']) for v in hold]
                # Independent odometry measures the contiguous stationary interval spanning HOLD.
                stationary=[]
                for row in observer.rows:
                    if row['state']=='STOP_HOLD' or stationary:
                        if abs(row['measured'])>=.05:
                            break
                        stationary.append(row['odom_stamp'])
                observed_hold=stationary[-1]-stationary[0] if stationary else 0.
                passed=bool(hold) and all(.3<=c<=.7 for c in clearances) and observed_hold>=2.-1e-6 and int(r['stop_count'])==1 and int(r['resume_count'])==1
                result.update(passed=passed,reason='RESUMED_THREE_METRES',hold_observed_s=observed_hold,
                              clearance_m=clearances[-1] if hold else None,resumed_m=archived_x-when_resumed)
                break
            if a.case in ('no_sign','adjacent') and x>=-13:
                result.update(passed=int(r['stop_count'])==0 and r['handoff']=='True',reason='CONTROL_SECTION_COMPLETE');break
            if t>210:
                result.update(reason='SIM_TIME_LIMIT');break
    except Exception as e:
        result['reason']=str(e)
        print('TRIAL_ERROR',repr(e),flush=True)
    finally:
        if observer.active and observer.client.service_is_ready():observer.enable(False)
        observer.close()
        # Gazebo can detach the renderer from ros2 launch's process group. Ask
        # our own transport partition to shut down while the server still listens.
        if 'gazebo' in procs:
            try:
                subprocess.run(['gz', 'service', '-s', '/server_control',
                                '--reqtype', 'gz.msgs.ServerControl', '--reptype', 'gz.msgs.Boolean',
                                '--timeout', '1200', '--req', 'stop: true'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4)
            except (OSError, subprocess.TimeoutExpired):
                pass
        for proc in reversed(list(procs.values())):
            if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
        end=time.monotonic()+12
        for proc in procs.values():
            try:proc.wait(timeout=max(.1,end-time.monotonic()))
            except subprocess.TimeoutExpired:pass
            # ros2 launch can return before its gz server descendant.
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
        stop_detached_server(out/'highbay_m4.sdf', os.environ['GZ_PARTITION'])
        for log in logs:log.close()
        result['states']=[r['state'] for r in observer.events]
        result['frames']={k:v+1 for k,v in observer.last_slot.items()}
        (out/'acceptance.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result),flush=True)
        observer.destroy_node();rclpy.try_shutdown()
    if not result['passed']:raise SystemExit(1)


if __name__=='__main__':main()
