#!/usr/bin/env python3
"""One local GEM07 field session. Start disabled, own one adapter, record from launch."""
from datetime import datetime
from e4_model_bundle import model_manifest
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Header, String
from std_srvs.srv import SetBool

ROOT=Path(__file__).resolve().parents[1]
CONFIG=ROOT/'src/sly_lane_following/config'
PAC_REPORTS=['/pacmod/'+k+'_rpt' for k in ('vehicle_speed','global','steering','brake','shift')]
PAC_CMDS=['/pacmod/'+k+'_cmd' for k in ('global','steering','accel','brake','shift')]
SENSORS=['/oak/rgb/image_raw','/oak/rgb/camera_info','/ouster/points','/joy',*PAC_REPORTS]
TOPICS=SENSORS+['/tf','/tf_static','/sly/lane/status','/sly/lane/local_path','/sly/control/request',
                '/sly/objects/observations','/sly/objects/raw_candidates','/sly/objects/timing','/sly/objects/model_status',
                '/sly/control/status','/sly/session/recording',*PAC_CMDS]
SPLIT_BYTES=1<<30
FREE_RESERVE_BYTES=2<<30


def module(name, **params):
    cmd=[sys.executable,'-m','sly_lane_following.'+name,'--ros-args']
    for key,v in params.items():
        cmd+=['-p',key+':='+str(v)]
    return cmd


def model_settings():
    device=os.environ.get('SLY_VISION_DEVICE','cuda')
    model=os.environ.get('SLY_LANE_MODEL','v3')
    if device not in ('cpu','cuda') or model not in ('v3','night'):
        raise ValueError('SLY_VISION_DEVICE must be cpu or cuda; SLY_LANE_MODEL must be v3 or night.')
    default=ROOT/'results/milestone4_stop_sign/models'
    stop_weights=Path(os.environ.get('SLY_STOP_WEIGHTS',str(default/'yolo11n.pt'))).expanduser().resolve(strict=True)
    road_weights=Path(os.environ.get('SLY_ROAD_USER_WEIGHTS',str(default/'person_cone_best.pt'))).expanduser().resolve(strict=True)
    return device,model,stop_weights,road_weights


def process_specs(session):
    """Existing sensor drivers may be shared. The session owns both RGB consumers and the adapter."""
    commands={}
    for name,topic,cmd in (
            ('camera',SENSORS[0],['ros2','launch','depthai_ros_driver','rgbd_pcl.launch.py','parent_frame:=oak_link']),
            ('ouster','/ouster/points',['ros2','launch','basic_launch','ouster_driver.launch.py']),
            ('dbw','/pacmod/global_rpt',['ros2','launch','basic_launch','dbw_only.launch.py']),
            ('joy','/joy',['ros2','run','joy','joy_node'])):
        if not session.count_publishers(topic):
            commands[name]=cmd
    device,model,stop_weights,road_weights=model_settings()
    import yaml
    cfg=yaml.safe_load((CONFIG/('real_enet_night.yaml' if model=='night' else 'real_enet.yaml')).read_text())
    cfg['enet_device']=device
    snapshot=session.out/'lane.yaml'
    snapshot.write_text(yaml.safe_dump(cfg,sort_keys=False))
    # Reuse the deployed model's checksum and real forward check, including CUDA libraries.
    subprocess.run([sys.executable,str(ROOT/'scripts/e4_check.py'),'gpu' if device=='cuda' else 'cpu',model],
                   check=True,timeout=90)
    commands['vision']=module('node',use_sim_time='false',reliable_input='false',config=snapshot,
                              control_config=CONFIG/'e4_pure_pursuit.yaml',image_topic=SENSORS[0],
                              camera_info_topic=SENSORS[1])
    commands['objects']=module('m4_objects',platform='e4',device=device,weights=stop_weights,
                               road_user_weights=road_weights)
    return commands


class Session(Node):
    def __init__(self,out,split_bytes=SPLIT_BYTES):
        super().__init__('sly_e4_session')
        self.out=out
        self.processes={}
        self.split_bytes=split_bytes
        self.model_ready=False
        self.expected_models={}
        self.files=[]
        self.status={}
        self.request_stop=False
        self.fault_at=None
        self.bag=out/'bag'
        self.ready=self.create_publisher(Header,'/sly/session/recording',2)
        self.create_subscription(DiagnosticArray,'/sly/control/status',self.on_status,10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String,'/sly/objects/model_status',self.on_models,qos)
        self.cli=self.create_client(SetBool,'/sly/control/enable')

    def on_models(self,msg):
        try:
            data=json.loads(msg.data)
            self.model_ready=bool(self.expected_models) and data.get('ready') is True and all(
                name in data and data[name]==value for name,value in self.expected_models.items())
        except (TypeError,ValueError,AttributeError):
            self.model_ready=False

    def on_status(self,msg):
        for s in msg.status:
            if s.name=='sly/control':
                self.status={p.key:p.value for p in s.values}
                if self.status.get('state')=='STOPPED' and self.fault_at is None:
                    self.log_event('STOPPED',self.status.get('reason'))
                    self.fault_at=time.monotonic()

    def log_event(self,event,detail):
        with (self.out/'events.jsonl').open('a') as f:
            f.write(json.dumps(dict(time=time.time(),event=event,detail=detail))+'\n')
        print(event,detail,flush=True)

    def launch(self,name,cmd):
        log=(self.out/(name+'.log')).open('w')
        self.files.append(log)
        self.processes[name]=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,
                                               cwd=ROOT,start_new_session=True)
        self.log_event('STARTED',name)

    def start(self,build_commands=process_specs):
        device,model,stop_weights,road_weights=model_settings()
        manifest=model_manifest(stop_weights,road_weights)
        self.expected_models=manifest['identity']
        (self.out/'model_manifest.json').write_text(json.dumps(
            dict(device=device,lane_model=model,**manifest),indent=2)+'\n')
        if shutil.disk_usage(self.out).free<=FREE_RESERVE_BYTES:
            raise RuntimeError('INSUFFICIENT_DISK_SPACE')
        self.launch('recorder',['ros2','bag','record','-s','sqlite3','--max-bag-size',str(self.split_bytes),
                                '-o',str(self.bag),*TOPICS])
        deadline=time.monotonic()+1.
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
        if any(self.count_publishers(t) for t in [*PAC_CMDS,'/sly/control/status','/sly/lane/status','/sly/objects/observations']):
            raise RuntimeError('COMPETING_ADAPTER_OR_PACMOD_COMMAND_PUBLISHERS')
        for name,cmd in build_commands(self).items():
            self.launch(name,cmd)
        self.launch('adapter',module('m4_adapter',platform='e4',mission_profile='marked_lap',start_mode='wait_lane',
                                     dry_run='false',hardware_config=CONFIG/'e4_gem07.yaml',diagnostics='true'))

    def recording_ready(self):
        if not self.model_ready or not list(self.bag.glob('*.db3')):
            return False
        # Verify that the recorder is actually subscribed to each live control input.
        return all(any(e.node_name=='rosbag2_recorder' for e in self.get_subscriptions_info_by_topic(t))
                   for t in SENSORS+['/sly/lane/status','/sly/control/request','/sly/objects/observations'])

    def monitor(self):
        previous=False
        next_check=0.
        while rclpy.ok() and not self.request_stop:
            rclpy.spin_once(self,timeout_sec=.04)
            now=time.monotonic()
            if self.fault_at is not None and now-self.fault_at>=2.:
                return
            if now<next_check:
                continue
            next_check=now+.10
            for name,p in self.processes.items():
                if p.poll() is not None:
                    raise RuntimeError(f'CHILD_EXIT {name} {p.returncode}')
            if shutil.disk_usage(self.out).free<=FREE_RESERVE_BYTES:
                raise RuntimeError('DISK_RESERVE_REACHED')
            if self.fault_at is None and self.recording_ready():
                h=Header(frame_id='GEM07')
                h.stamp=self.get_clock().now().to_msg()
                self.ready.publish(h)
                if not previous:
                    self.log_event('RECORDING','Sensor and perception subscriptions established. Enable is manual.')
                previous=True
            else:
                previous=False

    def shutdown(self):
        # Refuse any new enable by ceasing the recording heartbeat, request a stop,
        # keep sensor feedback and the recorder alive throughout the brake/Neutral sequence.
        if 'adapter' in self.processes and self.cli.service_is_ready():
            request=self.cli.call_async(SetBool.Request(data=False))
            deadline=time.monotonic()+6.
            while rclpy.ok() and time.monotonic()<deadline:
                rclpy.spin_once(self,timeout_sec=.05)
                if request.done() and self.status.get('e4_state') in ('IDLE','RELEASED'):
                    break
        order=['adapter',*[k for k in self.processes if k not in ('recorder','adapter')],'recorder']
        for key in order:
            p=self.processes.get(key)
            if p and p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:
                    p.wait(timeout=8 if key in ('adapter','recorder') else 4)
                except subprocess.TimeoutExpired:
                    self.log_event('CHILD_SHUTDOWN_TIMEOUT',key)
                    os.killpg(p.pid,signal.SIGTERM)
                    try:
                        p.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        self.log_event('CHILD_DID_NOT_EXIT',key)
        for f in self.files:
            f.close()


def main():
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    out=Path(os.environ.get('SLY_SESSION_DIR',str(ROOT/'results/e4')))/('gem07_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    session=Session(out)
    def finish(signum,frame):
        session.request_stop=True
    signal.signal(signal.SIGINT,finish)
    signal.signal(signal.SIGTERM,finish)
    print('GEM07 session',out,flush=True)
    try:
        session.start()
        session.monitor()
    except Exception as exc:
        session.log_event('FAULT',str(exc))
        raise
    finally:
        session.shutdown()
        session.destroy_node()
        rclpy.try_shutdown()


def preflight():
    import numpy as np
    import torch
    import torchvision
    import ultralytics
    from sly_lane_following.stop_yolo import RoadUserYolo
    device,model,stop_weights,road_weights=model_settings()
    print('Interpreter',sys.executable,'torch',torch.__version__,'torchvision',torchvision.__version__,
          'ultralytics',ultralytics.__version__,'device',device,flush=True)
    subprocess.run([sys.executable,str(ROOT/'scripts/e4_check.py'),'gpu' if device=='cuda' else 'cpu',model],
                   check=True,timeout=90)
    observer=RoadUserYolo(stop_weights,road_weights,device)
    manifest=model_manifest(stop_weights,road_weights)
    frame=np.zeros((384,640,3),dtype=np.uint8)
    observer.detect(frame)
    expected=manifest['identity']
    if (observer.metadata_sha256,observer.roi_sha256,observer.roi_version)!=(
        expected['road_user_metadata_sha256'],expected['road_user_roi_sha256'],expected['road_user_roi_version']):
        raise ValueError('Loaded detector identity differs from local deployment manifest')
    if observer.roi_version:
        from sly_lane_following.stop_yolo import refine_people
        # Exercise the optional regressor even if the synthetic full frame has no detections.
        box={'class_name':'person','confidence':1.,'xyxy':[16.,16.,40.,80.]}
        adjusted=refine_people(frame,[],[],[box],observer.roi_regressor)
        if len(adjusted)!=1 or not np.isfinite(adjusted[0]['xyxy']).all():
            raise ValueError('ROI preflight returned an invalid person box')
        print('ROI_FORWARD_OK',observer.roi_file,observer.roi_sha256)
    print('OBJECT_FORWARD_OK',json.dumps(manifest,sort_keys=True))


if __name__=='__main__':
    if sys.argv[1:]==['--preflight']:
        preflight()
    else:
        main()
