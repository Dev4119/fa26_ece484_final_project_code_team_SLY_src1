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

def fixture(out,fault,lidar_mode='clearance'):
    rclpy.init()
    n=Node('e4_mock_io')
    def pub(message,topic):
        return n.create_publisher(message,topic,10)
    lane=pub(DiagnosticArray,'/sly/lane/status');objects=pub(DiagnosticArray,'/sly/objects/observations')
    stops=pub(DiagnosticArray,'/sly/objects/stop_observations')
    branch=pub(DiagnosticArray,'/sly/objects/branch_status')
    path=pub(RosPath,'/sly/lane/local_path');req=pub(AckermannDriveStamped,'/sly/control/request')
    note=pub(String,'/sly/test/operator_note') if fault=='terminal_separate_record' else None
    info=pub(CameraInfo,'/oak/rgb/camera_info');image=pub(Image,'/oak/rgb/image_raw')
    separate='separate_' in fault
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
              post_override_commands=0,post_compete_commands=0,completed_after_fault=False)
    gap_cases = {'terminal_separate_recovery','terminal_separate_pair_gap','terminal_separate_lane_outage','terminal_separate_path_gap',
                 'terminal_separate_status_gap','terminal_separate_stop_gap','terminal_separate_aux_gap'}
    renew_cases = {'terminal_separate_reauthorize','terminal_separate_new_epoch'}
    extra_cases = renew_cases | {'terminal_separate_range_loss'}
    permit_count=0
    statuses=[]
    aux_health=[]
    state={}
    global_pub=pub(GlobalRpt,'/pacmod/global_rpt');speed_pub=pub(VehicleSpeedRpt,'/pacmod/vehicle_speed_rpt')
    steer_pub=pub(SystemRptFloat,'/pacmod/steering_rpt');brake_pub=pub(SystemRptFloat,'/pacmod/brake_rpt')
    shift_pub=pub(SystemRptInt,'/pacmod/shift_rpt')
    n.create_subscription(Header,'/sly/session/ready' if separate else '/sly/session/recording',lambda m:seen.update(allow=True),10)
    def status(m):
        if not m.status:return
        state.update({v.key:v.value for v in m.status[0].values})
        now=time.monotonic()
        s=state['state']
        if s=='LANE_TRACK' and state.get('road_users_health') and (not aux_health or state['road_users_health']!=aux_health[-1]):
            aux_health.append(state['road_users_health'])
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
        if (fault=='terminal_separate_compete' and seen['fault_at'] is not None
                and time.monotonic()-seen['fault_at']>.5 and state.get('reason')=='COMPETING_PUBLISHER'):
            seen['post_compete_commands']+=1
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
    if lidar_mode == 'stop-range':
        # Valid Ouster returns at sign height, with no ground in any coverage bin.
        scan=np.asarray([[6.,-1.,.6],[6.,-1.05,.65]],dtype='float32')
    points=create_cloud_xyz32(Header(frame_id='os_lidar'),scan)
    pic=Image(height=96,width=128,encoding='bgr8',step=384,data=bytes(96*384))
    future=None
    competing_pub=None
    empty_cloud=create_cloud_xyz32(Header(frame_id='os_lidar'), np.empty((0,3),dtype='float32'))
    solid=((np.array([[2.,0.,.1]])-mount[:3,3])@mount[:3,:3]).astype('float32')
    blocked_cloud=create_cloud_xyz32(Header(frame_id='os_lidar'), np.vstack([scan,solid]))
    recorder=None
    records=[]
    profiles=['lite','vision','fusion','disk'] if fault=='terminal_separate_record' else []
    devices=None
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
        if note:
            note.publish(String(data='fixture'))
        h=Header(stamp=stamp,frame_id='oak_rgb_camera_optical_frame')
        injected=seen['fault_at'] is not None
        sample=(empty_cloud if injected and fault=='terminal_separate_unknown' else
                blocked_cloud if injected and fault=='terminal_separate_obstacle' else points)
        if not (injected and fault=='terminal_separate_outage'):
            sample.header.stamp=stamp
            cloud_pub.publish(sample)
        if injected and fault=='terminal_separate_compete' and competing_pub is None:
            competing_pub=pub(SystemCmdFloat,'/pacmod/accel_cmd')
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
        lost=((fault in ('terminal_separate_recovery','terminal_separate_pair_gap') and 0<=elapsed<.85) or
              (fault=='terminal_separate_reauthorize' and 0<=elapsed<21.) or
              (fault=='terminal_separate_new_epoch' and 0<=elapsed<1.))
        if lost:
            rp.poses.clear()
        if fault != 'terminal_separate_path_gap' or not 0<=elapsed<.85:
            path.publish(rp)
        v=DiagnosticStatus(name='sly/lane/vision',message='VISION_VALID_PIXELS_ONLY',
                           values=[KeyValue(key='observation_mode',value='invalid' if lost else 'dual'),KeyValue(key='corridor_epoch',value='2' if fault=='terminal_separate_new_epoch' and elapsed>=1. else '1')])
        metric=DiagnosticStatus(name='sly/lane/metric_path',message='MODEL_GROUND_PROJECTION')
        if lost:
            v.message='NO_SUPPORTED_EGO_PAIR'
            metric.message='NO_RELIABLE_SINGLE_BOUNDARY'
        if lost and fault=='terminal_separate_pair_gap':
            v.message='CAMERA_INFO_MISSING'
            metric.message='VISION_INVALID'
        if fault != 'terminal_separate_status_gap' or not 0<=elapsed<.85:
            lane.publish(DiagnosticArray(header=h,status=[v,metric]))
        cmd=AckermannDriveStamped(header=h);cmd.drive.speed=0. if lost else .2;cmd.drive.steering_angle=0. if lost else .04
        # Keep images, status, path and vehicle feedback live; expire only the
        # matched lane triplet after the first movement of the isolated mock.
        if fault != 'terminal_separate_lane_outage' or not 0<=elapsed<.85:
            req.publish(cmd)
        box=[]
        # A measured-speed arc coordinate wraps around the mock's short test circuit.
        # Same portable face re-enters view on lap two; no lap index is sent to the adapter.
        progress=seen['travel']%6.
        if seen['requested'] and .05<progress<.65 and fault=='deadman':
            d=dict(valid='true',forward_m=str(3.5-progress),lateral_m='-2.05',
                   range_scan_stamp_ns=str(stamp.sec*10**9+stamp.nanosec))
            box=[DiagnosticStatus(name='stop sign',values=[KeyValue(key=k,value=v) for k,v in d.items()])]
        if fault=='terminal_separate_range_loss' and 0<=elapsed<2.:
            data={'xyxy':'[32,24,56,55]', 'box_height_fraction':'0.3','face_red_fraction':'0.6',
                  'valid':'false' if elapsed<1.2 else 'true','forward_m':'5','lateral_m':'2',
                  'range_scan_stamp_ns':str(stamp.sec*10**9+stamp.nanosec)}
            box=[DiagnosticStatus(name='stop sign',values=[KeyValue(key=k,value=v) for k,v in data.items()])]
        if fault != 'terminal_separate_aux_gap' or not 0<=elapsed<.85:
            objects.publish(DiagnosticArray(header=h,status=box))
            branch.publish(DiagnosticArray(header=h,status=[DiagnosticStatus(name='road_users',message='OK')]))
        if fault != 'terminal_separate_stop_gap' or not 0<=elapsed<.85:
            stops.publish(DiagnosticArray(header=h,status=box))
        if fault=='terminal_separate_record' and seen['actual_v']>.05:
            # Start after movement, let each recorder finalize and restart while driving.
            if devices is None:
                device_cmd=(['bash',str(ROOT/'scripts/e4.sh'),'devices'] if os.environ.get('SLY_TEST_FIELD_CLI')=='1'
                            else [sys.executable,str(ROOT/'scripts/e4_devices.py')])
                devices=subprocess.Popen(device_cmd,
                       stdout=(out/'devices.log').open('w'),stderr=subprocess.STDOUT,
                       env=dict(os.environ,SLY_SESSION_DIR=str(out)))
            if recorder is not None:
                child,profile,start=recorder
                if child.poll() is not None:
                    assert child.returncode==(1 if profile=='disk' else 0), profile
                    records.append(profile)
                    recorder=None
                elif now-start>4. and profile!='disk':
                    child.send_signal(signal.SIGINT)
                    recorder=(child,profile,math.inf)
            elif profiles:
                profile=profiles.pop(0)
                script=ROOT/'scripts/e4_record.py'
                cmd=(['bash',str(ROOT/'scripts/e4.sh'),'record',profile] if os.environ.get('SLY_TEST_FIELD_CLI')=='1'
                     else [sys.executable,str(script),profile])
                if profile=='vision':
                    cmd+=['--add','/sly/test/operator_note','--exclude','/sly/lane/local_path']
                if profile=='disk':
                    code=("import time,shutil; import e4_record as e; "
                          "original=shutil.disk_usage; start=time.monotonic(); "
                          "shutil.disk_usage=lambda p: original(p) if time.monotonic()-start<2.5 "
                          "else original(p)._replace(free=0); "
                          "e.record('lite',e.PROFILES['lite'],e.Path(e.os.environ['SLY_SESSION_DIR']))")
                    cmd=[sys.executable,'-c',code]
                env=dict(os.environ,SLY_SESSION_DIR=str(out),PYTHONPATH=str(ROOT/'scripts')+':'+os.getenv('PYTHONPATH',''))
                child=subprocess.Popen(cmd,env=env,stdout=(out/(profile+'.log')).open('w'),stderr=subprocess.STDOUT)
                recorder=child,profile,now
        if terminal and seen['allow'] and srv.service_is_ready():
            if not initial_rejected:
                if future is None:
                    future=srv.call_async(SetBool.Request(data=True))
                if future.done():
                    assert not future.result().success and future.result().message=='USE_LOCAL_TERMINAL_ENABLE'
                    initial_rejected=True
            elif (fault in renew_cases and permit_count==1 and key_pid and key_pid>0
                  and 'WAIT_REAUTHORIZE' in statuses and state.get('readiness_reason')=='AWAIT_OPERATOR'):
                if os.waitpid(key_pid,os.WNOHANG)[0]:
                    os.close(key_fd)
                    key_pid=None
            elif key_pid is None and (not separate or state.get('readiness_reason') == 'AWAIT_OPERATOR'):
                seen['requested']=True
                permit_count+=1
                key_pid,key_fd=pty.fork()
                if not key_pid:
                    if separate and os.environ.get('SLY_TEST_FIELD_CLI')=='1':
                        os.execvp('bash',['bash',str(ROOT/'scripts/e4.sh'),'enable','--terminal'])
                    os.execv(sys.executable,[sys.executable,'-m','sly_lane_following.terminal_permit'])
            elif key_pid is not None and key_pid>0 and seen['fault_at'] and (not separate or (fault=='terminal_separate_record' and len(records)==4)
                    or (fault in gap_cases and elapsed>1.4 and seen['actual_v']>.05)
                    or (fault in extra_cases and elapsed>2.5 and seen['actual_v']>.05
                        and (fault not in renew_cases or permit_count==2))):
                sig={**dict.fromkeys(gap_cases|extra_cases,signal.SIGINT),'terminal_separate_record':signal.SIGINT,'terminal_ctrl_c':signal.SIGINT,'terminal_kill':signal.SIGKILL,'terminal_stall':signal.SIGSTOP}[fault]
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
        if seen['fault_at'] and elapsed>1.5 and (parked or fault=='terminal_separate_compete') and state.get('state')=='STOPPED':
            seen['handback']=True
            break
    if devices is not None:
        devices.send_signal(signal.SIGINT)
        devices.wait(timeout=15)
        reused=(out/'devices.log').read_text()
        assert reused.count('REUSE existing publisher')==3 and 'START ' not in reused
    seen['records_finished_while_driving']=records
    seen['states']=statuses
    seen['final_reason']=state.get('reason')
    fault_ok={'deadman':seen['final_reason']=='DEADMAN_RELEASED' and len(seen['holds'])==2 and
                         min(seen['holds'],default=0)>=1.95 and seen['cmd_hold_brake'],
              'override':seen['final_reason']=='MANUAL_OVERRIDE' and seen['override_release'] is not None and
                          seen['post_override_commands']==0,
              'feedback':seen['final_reason'] in ('STALE_VEHICLE_SPEED','STALE_ODOMETRY')}
    if terminal:
        expected='OPERATOR_STOP' if fault=='terminal_ctrl_c' else 'TERMINAL_LOST'
        expected={'terminal_separate_recovery':'OPERATOR_STOP','terminal_separate_record': 'OPERATOR_STOP',
                  'terminal_separate_compete':'COMPETING_PUBLISHER',
                  **dict.fromkeys(gap_cases|extra_cases,'OPERATOR_STOP'),
                  'terminal_separate_obstacle':'OBSTACLE_IN_STOPPING_SPACE',
                  'terminal_separate_unknown':'UNCONFIRMED_FORWARD_SPACE'}.get(fault,expected)
        if lidar_mode=='stop-range' and fault=='terminal_separate_unknown':
            expected='INVALID_RANGE_SCAN'
        if fault=='terminal_separate_outage':
            expected=seen['final_reason'] if seen['final_reason'] in ('STALE_SCAN','SESSION_INPUTS_UNAVAILABLE') else 'STALE_SCAN'
        fault_ok[fault]=initial_rejected and seen['final_reason']==expected and seen['post_compete_commands']==0
        if fault=='terminal_separate_stop_gap':
            fault_ok[fault] &= 'WAIT_STOP_DETECTOR' in statuses and 'LANE_TRACK' in statuses[statuses.index('WAIT_STOP_DETECTOR')+1:]
        if fault in gap_cases-{'terminal_separate_aux_gap','terminal_separate_stop_gap'}:
            fault_ok[fault] &= ('WAIT_LANE_RECOVERY' in statuses and 'LANE_TRACK' in statuses[statuses.index('WAIT_LANE_RECOVERY')+1:])
        if fault in extra_cases:
            key='WAIT_REAUTHORIZE' if fault in renew_cases else 'WAIT_STOP_RANGE'
            fault_ok[fault] &= (key in statuses and 'LANE_TRACK' in statuses[statuses.index(key)+1:]
                               and permit_count==(2 if fault in renew_cases else 1))
        if fault=='terminal_separate_aux_gap':
            seen['aux_health']=aux_health
            fault_ok[fault] &= 'WAIT_LANE_RECOVERY' not in statuses and aux_health==['OK','STALE_AUX_DETECTION','OK']
        if fault=='terminal_stall' and key_pid==-1:
            os.kill(stopped_child,signal.SIGKILL)
        if key_pid is not None:
            os.close(key_fd)
            if separate and key_pid>0:
                if os.waitpid(key_pid,os.WNOHANG)[0]==0:
                    os.kill(key_pid,signal.SIGTERM)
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


def run(out,fault,lidar_mode='clearance'):
    out.mkdir(parents=True)
    rclpy.init()
    s=Session(out,split_bytes=256*1024,permit='keyboard' if fault.startswith('key_') else ('terminal' if fault.startswith('terminal_') else 'joy'),observe=fault=='observe',separate='separate_' in fault,lidar_mode=lidar_mode)
    try:
        s.start(lambda _:dict(mock_streams=[sys.executable,__file__,'fixture',str(out),fault,lidar_mode]))
        for key in ('road_user_sha256','road_user_metadata_sha256','road_user_roi_sha256'):
            wrong=dict(s.expected_models,ready=True)
            wrong[key]='0'*64
            s.on_models(String(data=json.dumps(wrong)))
            assert not s.model_ready, key
        s.monitor()
    finally:
        s.shutdown();s.destroy_node();rclpy.try_shutdown()
    import yaml
    if 'separate_' in fault:
        fixture_result=json.loads((out/'fixture_result.json').read_text())
        assert fixture_result['passed'] and not (out/'bag').exists()
        bags={}
        if fault=='terminal_separate_record':
            import rosbag2_py
            for bag_path in sorted(out.glob('record_*/bag')):
                reader=rosbag2_py.SequentialReader()
                reader.open(rosbag2_py.StorageOptions(uri=str(bag_path),storage_id='sqlite3'),
                            rosbag2_py.ConverterOptions('',''))
                counts={}
                while reader.has_next():
                    t,data,_=reader.read_next()
                    assert len(data)>0
                    counts[t]=counts.get(t,0)+1
                del reader
                profile=bag_path.parent.name.split('_')[1]
                assert counts['/sly/control/status'] and counts['/pacmod/global_rpt'] and counts['/sly/session/ready']
                assert ('/oak/rgb/image_raw' in counts)==(profile in ('vision','fusion'))
                assert ('/ouster/points' in counts)==(profile=='fusion')
                assert ('/sly/test/operator_note' in counts)==(profile=='vision')
                assert ('/sly/lane/local_path' in counts)==(profile!='vision')
                bags[bag_path.parent.name]=counts
            assert len(bags)==4 and 'DISK_RESERVE_REACHED' in (out/'disk.log').read_text()
        result=dict(passed=True,fixture=fixture_result,bags=bags,scope='isolated Humble mock PACMod')
        (out/'acceptance.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result));return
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
    (fixture if sys.argv[1]=='fixture' else run)(Path(sys.argv[2]),sys.argv[3] if len(sys.argv)>3 else 'deadman',sys.argv[4] if len(sys.argv)>4 else 'clearance')
