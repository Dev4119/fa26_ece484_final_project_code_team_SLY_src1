#!/usr/bin/env python3
"""One local GEM07 field session. Start disabled, own one adapter, record from launch."""
import argparse
from datetime import datetime
from uuid import uuid4
from e4_gpu_runtime import inference_environment, private_runtime
from e4_model_bundle import model_manifest
import json
from hashlib import sha256
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Header, String
from std_srvs.srv import SetBool
from e4_streams import CLOUD, DRIVERS, PAC_CMDS, PAC_REPORTS, SENSORS, StreamMonitor, TYPES

ROOT=Path(__file__).resolve().parents[1]
CONFIG=ROOT/'src/sly_lane_following/config'
PERMIT_TOPIC='/sly/operator/key_permission'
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
    stop_weights=Path(os.environ.get('SLY_STOP_WEIGHTS',str(default/'yolo11n.pt'))).expanduser().resolve(strict=False)
    road_weights=Path(os.environ.get('SLY_ROAD_USER_WEIGHTS',str(default/'person_cone_best.pt'))).expanduser().resolve(strict=False)
    return device,model,stop_weights,road_weights


def process_specs(session):
    """Existing sensor drivers may be shared. The session owns both RGB consumers and the adapter."""
    commands={}
    if not session.separate and not getattr(session,'perception_only',False):
        for name,(topics,cmd) in DRIVERS.items():
            if not any(session.count_publishers(t) for t in topics):
                commands[name]=cmd
        if session.permit=='joy' and not session.observe and not session.count_publishers('/joy'):
            commands['joy']=['ros2','run','joy','joy_node']
    device,model,stop_weights,road_weights=model_settings()
    import yaml
    cfg=yaml.safe_load((CONFIG/('real_enet_night.yaml' if model=='night' else 'real_enet.yaml')).read_text())
    cfg['enet_device']=device
    snapshot=session.out/'lane.yaml'
    snapshot.write_text(yaml.safe_dump(cfg,sort_keys=False))
    if session.modular:
        geometry = CONFIG/'e4_pure_pursuit.yaml'
        if getattr(session, 'field_outer', None):
            profile = yaml.safe_load(geometry.read_text())
            profile.update(yaml.safe_load((CONFIG/'gem07_field_width.yaml').read_text()))
            profile['field_outer_side'] = session.field_outer
            if session.field_outer == 'off':
                profile['field_island_turn'] = False
            profile['speed_limit_profile'] = str((CONFIG/profile['speed_limit_profile']).resolve())
            geometry = session.out/'field_control.yaml'
            geometry.write_text(yaml.safe_dump(profile))
        commands['centerline'] = module('e4_centerline', config=snapshot, control_config=geometry,
                                        footprint_diagnostics=str(session.diagnostics).lower(),
                                        e4_motion_preview=str(session.observe or session.diagnostics).lower())
        commands['pursuit'] = module('e4_pursuit', control_config=geometry,
                                      perception_only=str(session.perception_only).lower())
        if session.inference_python:
            from e4_check import selected_checkpoint
            checkpoint, expected = selected_checkpoint(model)
            try:
                if sha256(checkpoint.read_bytes()).hexdigest() != expected:
                    raise ValueError('CHECKPOINT_HASH_MISMATCH')
            except (OSError, ValueError) as exc:
                session.log_event('MODULE_UNAVAILABLE', {'module': 'vision', 'reason': str(exc)})
            else:
                commands['vision'] = module('e4_lane_detection', config=snapshot, reliable_input='false', match_camera_qos='true',
                                            process_on_pair='true', image_topic=SENSORS[0], camera_info_topic=SENSORS[1])
                commands['vision'][0] = session.inference_python
            if session.expected_models:
                commands['objects'] = module('m4_objects', platform='e4', device=device, weights=stop_weights,
                                             road_user_weights=road_weights)
                commands['objects'][0] = session.inference_python
        return commands
    # Reuse the deployed model's checksum and real forward check, including CUDA libraries.
    if session.local_cuda or session.private_cuda:
        subprocess.run([session.inference_python,__file__,'--preflight'],env=session.inference_env,
                       check=True,timeout=180)
    else:
        subprocess.run([sys.executable,str(ROOT/'scripts/e4_check.py'),'gpu' if device=='cuda' else 'cpu',model],
                       check=True,timeout=90)
    commands['vision']=module('node',use_sim_time='false',reliable_input='false',process_on_pair='true',config=snapshot,
                              control_config=CONFIG/'e4_pure_pursuit.yaml',image_topic=SENSORS[0],
                              camera_info_topic=SENSORS[1],perception_only=str(getattr(session,'perception_only',False)).lower(),
                              e4_motion_preview=str(session.observe or getattr(session,'perception_only',False) or session.diagnostics).lower(),
                              footprint_diagnostics=str(session.separate and session.diagnostics).lower())
    commands['objects']=module('m4_objects',platform='e4',device=device,weights=stop_weights,
                               road_user_weights=road_weights)
    for name in ('vision','objects'):
        commands[name][0]=session.inference_python
    return commands


class Session(Node):
    def __init__(self,out,split_bytes=SPLIT_BYTES,*,permit='joy',observe=False,local_cuda=False,private_cuda=False,
                 separate=False,diagnostics=True,perception_only=False,lidar_mode='clearance',modular=False,stop_sign=False):
        super().__init__('sly_manual_perception' if perception_only else 'sly_e4_session')
        self.perception_only=perception_only
        self.lidar_mode=lidar_mode
        self.separate=separate
        self.modular=modular
        self.stop_sign=stop_sign
        self.module_exits=set()
        self.last_can_warning=0.
        self.diagnostics=diagnostics
        watched=([*SENSORS[:3],'/sly/lane/status','/sly/objects/stop_observations'] if perception_only else TYPES)
        self.streams=StreamMonitor(self, watched) if separate else None
        self.permit=permit
        self.observe=observe
        self.local_cuda=local_cuda
        self.private_cuda=private_cuda
        self.runtime_error = None
        try:
            self.inference_python,self.inference_env=(private_runtime() if private_cuda else
                                                     (sys.executable,inference_environment(local_cuda)))
        except (OSError, RuntimeError) as exc:
            if not modular:
                raise
            self.inference_python, self.inference_env = None, None
            self.runtime_error = str(exc)
        self.permit_id='key_'+uuid4().hex if permit=='keyboard' and not observe else ''
        self.permit_topics=[] if observe or permit in ('terminal','operator') else [PERMIT_TOPIC if permit=='keyboard' else '/joy']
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
        if not perception_only:
            self.alive = self.create_publisher(Header, '/sly/session/alive', 2) if separate else None
            self.ready=self.create_publisher(Header,'/sly/session/ready' if separate else '/sly/session/recording',2)
            self.create_subscription(DiagnosticArray,'/sly/control/status',self.on_status,10)
        if modular and not perception_only:
            self.create_subscription(String, '/sly/control/startup_event', self.on_startup_event, 50)
            self.create_subscription(Log, '/rosout', self.on_rosout, 10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String,'/sly/objects/model_status',self.on_models,qos)
        self.diagnostic_file = None
        self.diagnostic_last = {}
        if separate and diagnostics:
            self.diagnostic_file = (out/'diagnostics.jsonl').open('x', buffering=1)
            self.files.append(self.diagnostic_file)
            self.create_subscription(DiagnosticArray,'/sly/lane/footprint_status',self.store_diagnostic,5)
            self.create_subscription(DiagnosticArray,'/sly/objects/timing',self.store_diagnostic,5)
        self.cli=None if perception_only else self.create_client(SetBool,'/sly/control/enable')

    def on_startup_event(self, msg):
        try:
            detail = json.loads(msg.data)
        except ValueError:
            self.log_event('INVALID_STARTUP_EVENT', msg.data[:160])
            return
        self.log_event('STARTUP_EVENT', detail)

    def on_rosout(self, msg):
        if ('no buffer space available' in msg.msg.lower() and
                ('can' in msg.name.lower() or 'can' in msg.msg.lower()) and
                time.monotonic()-self.last_can_warning >= 5.):
            self.last_can_warning = time.monotonic()
            self.log_event('CAN_BUFFER_WARNING', {'node': msg.name, 'detail': msg.msg,
                                                   'hint': '检查车内外急停状态和 CAN 通信。'})

    def store_diagnostic(self,msg):
        if self.diagnostic_file is None:
            return
        for row in msg.status:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            last=self.diagnostic_last.get(row.name)
            if last and 0<=stamp-last[0]<1. and last[1]==row.message:
                continue
            self.diagnostic_last[row.name]=(stamp,row.message)
            sample=dict(source_s=stamp,source=row.name,reason=row.message,
                        fields={item.key:item.value for item in row.values})
            self.diagnostic_file.write(json.dumps(sample)+'\n')

    def on_models(self,msg):
        try:
            data=json.loads(msg.data)
            self.model_ready=bool(self.expected_models) and data.get('ready') is True and all(
                name in data and data[name]==value for name,value in self.expected_models.items())
        except (TypeError,ValueError,AttributeError):
            self.model_ready=False

    def on_status(self,msg):
        self.store_diagnostic(msg)
        for s in msg.status:
            if s.name=='sly/control':
                old=(self.status.get('state'),self.status.get('reason'),self.status.get('readiness_reason'))
                self.status={p.key:p.value for p in s.values}
                current=(self.status.get('state'),self.status.get('reason'),self.status.get('readiness_reason'))
                if self.separate and current!=old:
                    self.log_event('TASK_STATE',dict(zip(('state','reason','readiness'),current)))
                    if current[0] in ('WAIT_LANE_RECOVERY','CACHED_PATH') and old[0]!=current[0]:
                        self.log_event('LANE_TIMING',self.streams.lane_timing())
                if self.status.get('state')=='STOPPED' and old[0]!='STOPPED':
                    self.log_event('STOPPED',self.status.get('reason'))
                    if not self.modular:
                        self.fault_at=time.monotonic()

    def log_event(self,event,detail):
        with (self.out/'events.jsonl').open('a') as f:
            f.write(json.dumps(dict(time=time.time(),event=event,detail=detail))+'\n')
        print(event,detail,flush=True)

    def launch(self,name,cmd):
        log=(self.out/(name+'.log')).open('w')
        self.files.append(log)
        self.processes[name]=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,
                                               cwd=ROOT,start_new_session=True,
                                               env=self.inference_env if name in ('vision','objects') else None)
        self.log_event('STARTED',name)

    def start(self,build_commands=process_specs):
        device,model,stop_weights,road_weights=model_settings()
        try:
            manifest=model_manifest(stop_weights,road_weights)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            if not self.modular:
                raise
            manifest = {'identity': {}, 'object_model_error': str(exc)}
            self.log_event('MODULE_UNAVAILABLE', {'module': 'objects', 'reason': str(exc)})
        if self.runtime_error:
            self.log_event('MODULE_UNAVAILABLE', {'module': 'inference_runtime', 'reason': self.runtime_error})
        self.expected_models=manifest['identity']
        (self.out/'model_manifest.json').write_text(json.dumps(
            dict(device=device,lane_model=model,local_cuda=self.local_cuda,inference_python=self.inference_python,permit=self.permit,
                 observe=self.observe,lidar_mode=self.lidar_mode,modular=self.modular,stop_sign=self.stop_sign,perception_only=self.perception_only,start_mode='wait_lane',separate=self.separate,diagnostics=self.diagnostics,
                 hardware_config=str(CONFIG/'e4_gem07.yaml'),**manifest),indent=2)+'\n')
        if not self.separate and shutil.disk_usage(self.out).free<=FREE_RESERVE_BYTES:
            raise RuntimeError('INSUFFICIENT_DISK_SPACE')
        if not self.separate:
            self.launch('recorder',['ros2','bag','record','-s','sqlite3','--max-bag-size',str(self.split_bytes),
                                '-o',str(self.bag),*TOPICS,*self.permit_topics])
        deadline=time.monotonic()+1.
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
        exclusive=['/sly/control/status','/sly/control/request','/sly/lane/status','/sly/objects/observations']
        if not self.perception_only:
            exclusive.extend(PAC_CMDS)
        if self.modular:
            exclusive.extend(('/sly/auto/frame','/sly/lane/path_frame','/sly/lane/evidence'))
        conflicts = {}
        for topic in exclusive:
            publishers = self.get_publishers_info_by_topic(topic)
            if publishers:
                conflicts[topic] = sorted({p.node_namespace.rstrip('/')+'/'+p.node_name for p in publishers})
        if conflicts:
            self.log_event('COMPETING_PUBLISHERS', conflicts)
            raise RuntimeError('COMPETING_ADAPTER_OR_PACMOD_COMMAND_PUBLISHERS')
        for name,cmd in build_commands(self).items():
            try:
                self.launch(name,cmd)
            except OSError as exc:
                if not self.modular:
                    raise
                self.log_event('MODULE_UNAVAILABLE', {'module': name, 'reason': str(exc)})
        if self.perception_only:
            return
        self.launch('adapter',module('m4_adapter',platform='e4',lidar_mode=self.lidar_mode,mission_profile='marked_lap',start_mode='wait_lane',
                                     dry_run=str(self.observe).lower(),operator_input=self.permit,
                                     hardware_config=CONFIG/'e4_gem07.yaml',diagnostics=str(self.diagnostics).lower(),
                                     independent_recorder=str(self.separate).lower(),
                                     **({'modular_stack':'true','stop_sign':str(self.stop_sign).lower()} if self.modular else {}),
                                     **({'turn_field_config': str(self.out/'field_control.yaml')}
                                        if self.modular and getattr(self,'field_outer',None) in ('left','right') else {}),
                                     **({'keyboard_session': self.permit_id} if self.permit_id else {})))

    def recording_ready(self):
        if not self.model_ready or not list(self.bag.glob('*.db3')):
            return False
        # Verify that the recorder is actually subscribed to each live control input.
        required=SENSORS+['/sly/lane/status','/sly/control/request','/sly/objects/observations']
        if self.permit=='joy' and not self.observe:
            required.append('/joy')
        return all(any(e.node_name=='rosbag2_recorder' for e in self.get_subscriptions_info_by_topic(t))
                   for t in required)

    def monitor(self):
        previous=False
        last_blocker=None
        next_check=0.
        last_stream_state={}
        while rclpy.ok() and not self.request_stop:
            rclpy.spin_once(self,timeout_sec=.04)
            now=time.monotonic()
            if self.fault_at is not None and now-self.fault_at>=2.:
                return
            if now<next_check:
                continue
            next_check=now+.10
            for name,p in self.processes.items():
                if p.poll() is not None and name not in self.module_exits:
                    if not self.modular:
                        raise RuntimeError(f'CHILD_EXIT {name} {p.returncode}')
                    self.module_exits.add(name)
                    self.log_event('MODULE_EXIT', {'module': name, 'returncode': p.returncode, 'log': str(self.out/(name+'.log'))})
            if not self.separate and shutil.disk_usage(self.out).free<=FREE_RESERVE_BYTES:
                raise RuntimeError('DISK_RESERVE_REACHED')
            if self.modular:
                # Input/readiness decisions belong to the consuming module. The
                # heartbeat only confirms that this supervisor is still running.
                for topic, hz, age, state in self.streams.measures():
                    if last_stream_state.get(topic) != state:
                        last_stream_state[topic] = state
                        recent = self.streams.samples[topic]
                        detail = dict(topic=topic, health=state, rate_hz=hz, age_s=age,
                                      source_s=recent[-1][1] if recent else None)
                        if self.stop_sign and topic == CLOUD and state != 'OK':
                            detail['effect'] = '牌距不可用，无法确认新停车事件；视觉检测独立运行。'
                        self.log_event('STREAM', detail)
                inputs_ready=True
            elif self.separate:
                blocker='MODEL_NOT_READY' if not self.model_ready else self.streams.first_failure()
                if blocker!=last_blocker:
                    self.log_event('INPUT_NOT_READY' if blocker else 'INPUTS_FRESH', blocker or 'GEM07')
                    last_blocker=blocker
                inputs_ready=not blocker
            else:
                inputs_ready=self.recording_ready()
            if self.perception_only:
                continue
            if self.separate and self.fault_at is None and (self.modular or self.model_ready):
                alive = Header(frame_id='GEM07')
                alive.stamp = self.get_clock().now().to_msg()
                self.alive.publish(alive)
            if self.fault_at is None and inputs_ready:
                h=Header(frame_id='GEM07')
                h.stamp=self.get_clock().now().to_msg()
                self.ready.publish(h)
                if not previous and not self.separate:
                    self.log_event('RECORDING','Observation only.' if self.observe else 'Sensor and perception subscriptions established. Enable is manual.')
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


def main(args):
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    out=Path(os.environ.get('SLY_SESSION_DIR',str(ROOT/'results/e4')))/('gem07_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    session=Session(out,permit=args.permit,observe=args.observe,local_cuda=args.device=='cuda-local',
                    private_cuda=args.device=='cuda-private',separate=args.stack or args.perception_only,
                    modular=args.perception_only or (args.stack and args.permit=='operator'),stop_sign=args.stop_sign,
                    diagnostics=args.diagnostics or not (args.stack or args.perception_only),perception_only=args.perception_only,lidar_mode=args.lidar_mode)
    session.field_outer = args.field_outer
    def finish(signum,frame):
        session.request_stop=True
    signal.signal(signal.SIGINT,finish)
    signal.signal(signal.SIGTERM,finish)
    if session.modular:
        print(('STOP 自动停车已启用；新停车事件须有可靠牌距。' if args.stop_sign else
               '仅巡线；STOP、行人、锥桶及可用牌距仅供观察。'), flush=True)
    if args.lidar_mode == 'stop-range':
        print('Ouster 用于 STOP 测距，前方通行由驾驶员判断。', flush=True)
    print('GEM07', CONFIG/'e4_gem07.yaml', 'observe' if args.observe else args.permit, args.start_mode,args.model,args.device,'LiDAR:',args.lidar_mode,out,flush=True)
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
    # Blank frames may never exercise the TorchVision custom operator used on real boxes.
    if device=='cuda' and os.getenv('SLY_PRIVATE_GPU_PREFIX'):
        import ctypes
        prefix=Path(os.environ['SLY_PRIVATE_GPU_PREFIX']).resolve()
        if (torch.__version__!='2.7.1+cu128' or torchvision.__version__!='0.22.1+cu128'
                or torch.version.cuda!='12.8' or Path(sys.prefix).resolve()!=prefix):
            raise RuntimeError('Unexpected private CUDA interpreter or wheel versions')
        ctypes.CDLL('libcublasLt.so.12')
        loaded={Path(line.split(maxsplit=5)[5].strip()).resolve()
                for line in Path('/proc/self/maps').read_text().splitlines() if '/libcublasLt.so.12' in line}
        if not loaded or any(not lib.is_relative_to(prefix) for lib in loaded):
            raise RuntimeError(f'cuBLASLt loaded outside the private environment: {loaded}')
        print('Private cuBLASLt:', *loaded, flush=True)
    boxes=torch.tensor([[0.,0.,10.,10.],[0.,0.,10.,10.]],device=device)
    scores=torch.tensor([1.,.5],device=device)
    if torchvision.ops.nms(boxes,scores,.5).tolist()!=[0]:
        raise RuntimeError('TorchVision NMS failed on '+device)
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


def parse_args():
    parser=argparse.ArgumentParser(description='GEM07 marked-lane session and model preflight.')
    parser.add_argument('--perception-only',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--lidar-mode', choices=('clearance','stop-range'), default='stop-range',
                        help='stop-range uses LiDAR for STOP ranging only on a supervised marked course')
    parser.add_argument('--field-outer', choices=('left', 'right', 'off'),
                        help='enable GEM07 field width; specify perimeter side in travel direction or off for width only')
    parser.add_argument('--stop-sign', action='store_true', help='enable STOP events confirmed by RGB and LiDAR')
    parser.add_argument('--stack',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--diagnostics',action='store_true',help='log scan timing and lane-footprint diagnostics')
    parser.add_argument('--preflight',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--observe',action='store_true',help='record and infer without actuator publishers')
    parser.add_argument('--permit',choices=('joy','keyboard','terminal','operator'))
    parser.add_argument('--start-mode',choices=('wait_lane','debug_straight'),default='wait_lane')
    parser.add_argument('--device',choices=('cuda','cuda-local','cuda-private','cpu'),default=os.getenv('SLY_VISION_DEVICE'))
    parser.add_argument('--model',choices=('v3','night'),default=os.getenv('SLY_LANE_MODEL','v3'))
    args=parser.parse_args()
    args.device=args.device or ('cuda-private' if args.stack else 'cuda')
    if args.perception_only:
        if args.permit or args.stack or args.preflight:
            parser.error('perception runs only the lane and object nodes')
        args.observe=True
    args.permit=args.permit or ('operator' if args.stack else 'joy')
    if args.permit=='operator' and not args.stack:
        parser.error('operator permission requires stack')
    if args.stack and args.permit not in ('operator','terminal'):
        parser.error('stack uses operator permission; session supports joystick or legacy keyboard permission.')
    if args.field_outer and not (args.perception_only or (args.stack and args.permit=='operator')):
        parser.error('--field-outer requires modular stack or perception')
    if args.stop_sign and not (args.stack and args.permit=='operator'):
        parser.error('--stop-sign is available on the modular stack')
    if args.stack and args.device=='cpu' and not args.observe:
        parser.error('CPU observation requires --observe.')
    if args.start_mode=='debug_straight':
        parser.error('GEM07 lacks measured heading for debug_straight. In Highbay use: bash scripts/m4_highbay.sh debug_straight results/debug_start_01')
    if args.device not in ('cuda','cuda-local','cuda-private','cpu') or args.model not in ('v3','night'):
        parser.error('Invalid inference device or lane model')
    return args


if __name__=='__main__':
    args=parse_args()
    os.environ['SLY_VISION_DEVICE']='cpu' if args.device=='cpu' else 'cuda'
    os.environ['SLY_LANE_MODEL']=args.model
    if args.preflight and args.device=='cuda-private':
        python,env=private_runtime()
        subprocess.run([python,str(ROOT/'scripts/e4_check.py'),'ros'],env=env,check=True)
        sys.exit(subprocess.run([python,__file__,'--preflight'],env=env).returncode)
    if args.preflight and args.device=='cuda-local':
        # A new interpreter must see LD_LIBRARY_PATH before loading any CUDA DSO.
        sys.exit(subprocess.run([sys.executable,__file__,'--preflight'],
                                env=inference_environment(True)).returncode)
    if args.preflight:
        preflight()
    else:
        main(args)
