"""One marked-start driving stack for all Milestone 4 closed-loop acceptance trials."""
import argparse
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64, String

import highbay_experiment as route
from m4_lap_node import digest
from m4_lap_score import CourseScore
from m4_lap_finish import OdomFinish
from m4_lap_audit import run as audit_observations
from m4_lap_world import build_world
from run_m4_highbay import Observer, PACKAGE, ROOT, seconds, stop_detached_server

SCRIPTS = ROOT/'scripts'
MODELS = ROOT/'results/milestone4_stop_sign/models'
CASES = ('bend','intrusion','repeat','two_laps')


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def fingerprint(params, control, out):
    sources = {p.name: digest(p) for p in (PACKAGE/'sly_lane_following').glob('*.py')
               if p.name not in ('offline.py','night_augmentation.py')}
    inputs = {'models/enet_v3.pth': digest(ROOT/'models/enet_v3.pth'),
              'config/highbay_enet.yaml': digest(PACKAGE/'config/highbay_enet.yaml'),
              'odometry_finish': digest(SCRIPTS/'m4_lap_finish.py'),
              'control.yaml': digest(control)}
    if 'obstacle_blind_margin_m' in params['adapter']:
        inputs['field_scene_generator'] = digest(SCRIPTS/'m4_marking_trial.py')
        inputs['field_scene_track_mesh'] = digest(Path('/workspace/gem_simulator/gem_gazebo/models/highbay_track/meshes/highbay_track.dae'))
    for key in ('weights','road_user_weights'):
        if key in params['objects']:
            weight = Path(params['objects'][key])
            inputs[weight.name] = digest(weight)
            if key=='road_user_weights':
                sidecar = weight.with_suffix('.json')
                inputs[sidecar.name] = digest(sidecar)
                metadata = json.loads(sidecar.read_text())
                if metadata.get('roi_regression'):
                    roi = weight.parent / metadata['roi_file']
                    if roi.parent.resolve() != weight.parent.resolve() or digest(roi) != metadata['roi_sha256']:
                        raise ValueError('Road-user ROI model hash or location differs from metadata')
                    inputs[roi.name] = metadata['roi_sha256']
    from ament_index_python.packages import get_package_share_directory, get_package_prefix
    sim_share=Path(get_package_share_directory('gem_gazebo'))
    sim_desc=Path(get_package_share_directory('gem_description'))
    for dep in (sim_share/'config/gz_bridge.yaml',sim_share/'config/gem_ackermann_control_params_ros2.yaml',
                sim_desc/'urdf/gem.urdf.xacro',PACKAGE/'launch/sim.launch.py',
                Path(get_package_prefix('sly_lane_following'))/'lib/sly_lane_following/sim_ackermann'):
        inputs[dep.name]=digest(dep)
    instrumented=SCRIPTS/'m4_lap_sim.launch.py'
    if instrumented.exists():
        inputs[instrumented.name]=digest(instrumented)
    actual = {}
    for role in params:
        info = json.loads((out/(role+'_imports.json')).read_text())
        for name, record in info['sources'].items():
            p = Path(record['path'])
            if not p.is_relative_to(PACKAGE.resolve()) or sources.get(p.name)!=record['sha256']:
                raise RuntimeError('Import differs from current source '+str(p))
        actual[role] = {name:v['sha256'] for name,v in info['sources'].items()}
    normalized = {role:{k:(Path(v).name if isinstance(v,Path) else v) for k,v in kv.items()}
                  for role,kv in params.items()}
    model = dict(sources=sources, inputs=inputs, args=normalized, imports=actual)
    model['sha256'] = hashlib.sha256(json.dumps(model, sort_keys=True).encode()).hexdigest()
    return model


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',choices=CASES)
    parser.add_argument('out',type=Path)
    parser.add_argument('--marking-section', choices=('straight3','straight5','curve3','curve5','blind','neighbor','stop'))
    parser.add_argument('--local-pose',nargs=3,type=float,metavar=('X','Y','YAW'),
                        help='Local bend diagnostic. This scene cannot qualify a formal run.')
    parser.add_argument('--local-distance',type=float,default=22.)
    parser.add_argument('--shorts',nargs=3,type=Path,metavar=('BEND','INTRUSION','REPEAT'))
    parser.add_argument('--field-course', action='store_true',
                        help='fixed-width long bend, inner gap and adjacent exit fixture')
    parser.add_argument('--engineering-probe',action='store_true',
                        help='Unqualified development observation before the new detector/media is available')
    a=parser.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID','0')=='0':
        parser.error('Use a nonzero localhost ROS domain')
    if a.local_pose and (a.case!='bend' or a.local_distance<=0):
        parser.error('A local diagnostic requires bend and a positive length')
    if a.case=='two_laps' and (not a.shorts or a.engineering_probe):
        parser.error('Formal two laps requires three matching passed short trials')
    out=a.out.resolve()
    out.mkdir(exist_ok=False,parents=True)
    os.environ['GZ_PARTITION']='m4_lap_'+str(os.getpid())
    os.environ['YOLO_CONFIG_DIR']='/tmp'
    scenario='intrusion' if a.case=='intrusion' else 'lap'
    world,truth=build_world(out,scenario)
    geometry=json.loads(truth.read_text())
    spawn_x={'bend':-8.,'two_laps':-8.,'repeat':-30.,'intrusion':-38.}[a.case]
    spawn_y,spawn_yaw=0.,0.
    if a.local_pose:
        spawn_x,spawn_y,spawn_yaw=a.local_pose
    if a.marking_section and (a.case != 'bend' or a.local_pose or a.engineering_probe):
        parser.error('--marking-section requires the recorded bend runner')
    route.OUT=out
    track=route.Track('full-lap')
    if a.field_course:
        if a.marking_section:
            parser.error('Select either the field course or a single marking section')
        from m4_marking_trial import make_section
        make_section(world,track,'field',5)
    if a.marking_section:
        from m4_marking_trial import make_section, pose_at
        variant = a.marking_section
        length = int(variant[-1]) if variant[-1].isdigit() else (18 if variant=='blind' else 5)
        shape = variant[:-1] if variant[-1].isdigit() else variant
        entry, section_exit = make_section(world, track, shape, length)
        a.local_pose = pose_at(track, entry-8.)
        spawn_x, spawn_y, spawn_yaw = a.local_pose
        a.local_distance = 8.+length+4.5+3.
    config=PACKAGE/'config'
    control=out/'control.yaml'
    cfg=yaml.safe_load((config/'sim_pure_pursuit.yaml').read_text())
    if a.field_course:
        cfg.update(yaml.safe_load((config/'highbay_field.yaml').read_text()))
    cfg['adaptive_speed']=True
    control.write_text(yaml.safe_dump(cfg,sort_keys=True))
    params=dict(lane=dict(config=config/'highbay_enet.yaml',control_config=control,
                          image_topic='/camera/image_raw',camera_info_topic='/camera/camera_info',reliable_input='true'),
                objects=dict(platform='sim',weights=MODELS/'yolo11n.pt',device='cuda'),
                adapter=dict(platform='sim',dry_run='false',mission_profile='marked_lap',start_mode='wait_lane',
                             adaptive_speed='true',mission_speed_limit=0.2,diagnostics='true'))
    if a.field_course:
        # Last positive centered-cone return was at 1.80 m from the bumper.
        # This margin acts on positive hits only, ahead of the lidar blind wedge.
        params['adapter']['obstacle_blind_margin_m'] = 1.8
    if not a.engineering_probe:
        params['objects']['road_user_weights']=MODELS/'person_cone_best.pt'
    procs={}
    logs=[]
    def launch(name, cmd):
        log=(out/(name+'.log')).open('w')
        logs.append(log)
        procs[name]=subprocess.Popen(list(map(str,cmd)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def alive():
        for name,p in procs.items():
            if p.poll() is not None:
                raise RuntimeError(f'{name} exited {p.returncode}, see {name}.log')

    def interrupted(sig, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    rclpy.init(args=[])
    observer=Observer(out,record_views=False)
    recent_scans=deque(maxlen=32)
    observer.create_subscription(PointCloud2,'/scan/points',lambda msg:recent_scans.append(msg),2)
    terminal=observer.create_publisher(Float64,'/sly/control/terminal_speed_limit',5)
    raw=(out/'raw_candidates.jsonl').open('w',buffering=1)
    model_report={}
    def model_loaded(msg):
        model_report.update(json.loads(msg.data))
        write_json(out/'loaded_models.json', model_report)
    observer.create_subscription(String,'/sly/objects/model_status',model_loaded,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    timing=(out/'detection_latency.jsonl').open('w',buffering=1)
    def latency(msg):
        for status in msg.status:
            timing.write(json.dumps(dict(t=seconds(msg.header),**{v.key:json.loads(v.value) for v in status.values}))+'\n')
    observer.create_subscription(DiagnosticArray,'/sly/objects/timing',latency,10)
    def candidates(msg):
        raw.write(json.dumps(dict(t=seconds(msg.header), boxes=[dict(name=s.name,**{v.key:v.value for v in s.values})
                                                              for s in msg.status]))+'\n')
    observer.create_subscription(DiagnosticArray,'/sly/objects/raw_candidates',candidates,10)
    result=dict(case=a.case,local_pose=a.local_pose,engineering_probe=a.engineering_probe,passed=False,successful_enables=0)
    reason='INCOMPLETE'
    scorer=None
    signature=None
    started=time.monotonic()
    try:
        for role,items in params.items():
            for k in ('weights','road_user_weights'):
                if k in items and not items[k].is_file():
                    raise FileNotFoundError(items[k])
        sim=SCRIPTS/'m4_lap_sim.launch.py'
        if a.engineering_probe and not sim.exists():
            sim=PACKAGE/'launch/sim.launch.py'
        launch('gazebo',['ros2','launch',sim,'world:='+str(world),'x:='+str(spawn_x),'y:='+str(spawn_y),'yaw:='+str(spawn_yaw)])
        if not a.engineering_probe:
            launch('media',[sys.executable,SCRIPTS/'m4_lap_media.py','record',out])
        for role,items in params.items():
            cmd=[sys.executable,'-u',SCRIPTS/'m4_lap_node.py',role,out,'--ros-args','-p','use_sim_time:=true']
            for key,value in items.items():
                cmd+=['-p',f'{key}:={value}']
            if role=='lane':
                cmd+=['-p','trace_path:='+str(out/'lane_trace.jsonl')]
            launch(role,cmd)
        last_reject=None
        until=time.monotonic()+140
        while time.monotonic()<until:
            observer.pump(.2)
            alive()
            if not (observer.odom and observer.lane and observer.info.get('stamp') and observer.client.service_is_ready()):
                continue
            if not a.engineering_probe and not (out/'media_ready.json').is_file():
                continue
            if a.field_course and not any(endpoint.node_name == 'ackermann_controller'
                    for endpoint in observer.get_subscriptions_info_by_topic('/ackermann_cmd')):
                continue
            if not model_report.get('ready'):
                continue
            if signature is None:
                if model_report['stop_sha256']!=digest(params['objects']['weights']):
                    raise ValueError('STOP inference loaded different weights')
                if not a.engineering_probe and model_report['road_user_sha256']!=digest(params['objects']['road_user_weights']):
                    raise ValueError('Road-user inference loaded different weights')
                if not a.engineering_probe:
                    sidecar = Path(params['objects']['road_user_weights']).with_suffix('.json')
                    metadata = json.loads(sidecar.read_text())
                    if (model_report.get('road_user_metadata_sha256') != digest(sidecar)
                            or model_report.get('road_user_roi_sha256') != metadata.get('roi_sha256')
                            or model_report.get('road_user_roi_version') != metadata.get('roi_regression')):
                        raise ValueError('Road-user inference metadata or ROI differs from on-disk profile')
                signature=fingerprint(params,control,out)
                write_json(out/'driving_version.json',signature)
                for expected,path in zip(('bend','intrusion','repeat'),a.shorts or []):
                    prior=json.loads((path/'acceptance.json').read_text())
                    if prior.get('case')!=expected or not prior.get('passed') or prior.get('local_pose') or prior.get('sha256')!=signature['sha256']:
                        raise RuntimeError(f'Prior {expected} trial failed or used different source, parameters or weights')
            reply=observer.enable(True)
            if reply and reply.success:
                result['successful_enables']=1
                break
            if reply and last_reject!=reply.message:
                last_reject=reply.message
                print('Waiting to enable:',last_reject,flush=True)
        else:
            raise RuntimeError(f'Startup timeout: {last_reject}, {observer.info}, lane={observer.lane}')
        observer.start=observer.odom_stamp
        scorer=CourseScore(track,spawn_x,a.case,observer.start)
        scorer.marking_challenge = a.marking_section
        if a.field_course and a.case == 'bend':
            scorer.distance=52.
        if a.local_pose:
            track.previous_s=track.project(spawn_x,spawn_y)[0]
            scorer.distance=.9*a.local_distance
        finisher=OdomFinish(a.case,observer.odom,a.local_distance if a.local_pose else (11. if a.case=='intrusion' else 57. if a.field_course and a.case=='bend' else 34.))
        observer.active=True
        write_json(out/'armed.json',dict(sim_stamp=observer.start,spawn_x=spawn_x,spawn_y=spawn_y,spawn_yaw=spawn_yaw))
        last_stamp=-1.
        last_callback=time.monotonic()
        progress_mark=0.
        last_motion=observer.start
        next_report=0.
        terminal_release=None
        with (out/'route_scores.jsonl').open('w',buffering=1) as stream:
            until=time.monotonic()+(10500 if a.case in ('repeat','two_laps') else 1600)
            while time.monotonic()<until:
                observer.pump(.035)
                alive()
                if not observer.rows:
                    if time.monotonic()-last_callback>8:
                        reason="NO_TELEMETRY";break
                    continue
                row=observer.rows[-1]
                if row['odom_stamp']==last_stamp:
                    if time.monotonic()-last_callback>5:
                        reason='ODOMETRY_INTERRUPTED'
                        break
                    continue
                last_stamp=row['odom_stamp']
                last_callback=time.monotonic()
                metric=scorer.measure(row)
                terminal.publish(Float64(data=finisher.update(row)))
                stream.write(json.dumps(dict(t=last_stamp,**metric))+'\n')
                if last_stamp>=next_report:
                    print('progress',round(scorer.last_progress,2),row['state'],row['reason'],
                          'margin',round(metric['footprint_margin_m'],3),flush=True)
                    next_report=last_stamp+20
                if terminal_release is not None:
                    if (row['state']=='STOPPED' and row['reason']=='OPERATOR_STOP'
                            and float(row['speed'])==0. and abs(row['measured'])<=1e-6
                            and last_stamp-terminal_release>=.5):
                        reason='FINISHED_STATIONARY';break
                    if last_stamp-terminal_release>3.:
                        reason='FINAL_STANDSTILL_UNCONFIRMED';break
                    continue
                if a.marking_section=='blind' and row['state']=='WAIT_REAUTHORIZE' and abs(row['measured'])<.01:
                    reason='UNSUPPORTED_STATIONARY';break
                if row['state']=='STOPPED':
                    if abs(row['measured'])>.01:
                        continue
                    reason=('OBSTACLE_RESPONSE' if a.case=='intrusion' and row['reason']=='OBSTACLE_IN_STOPPING_SPACE'
                            else row['reason'])
                    break
                if finisher.done is not None and last_stamp-finisher.done>.5 and abs(row['measured'])<.01:
                    if a.case=='two_laps':
                        # The terminal speed cap was set to zero at the second gate.
                        # End the one-enable session automatically at physical rest,
                        # and keep observing actual zero commands and motion afterward.
                        if last_stamp-finisher.done>35.:
                            reason='FINAL_STANDSTILL_TIMEOUT';break
                        if abs(row['measured'])<=1e-6:
                            reply=observer.enable(False)
                            if not reply or not reply.success:
                                raise RuntimeError('Terminal disable service failed')
                            terminal_release=last_stamp
                            result['automatic_terminal_release_s']=last_stamp
                        continue
                    reason='FINISHED_STATIONARY';break
                if finisher.travel>progress_mark+.04:
                    progress_mark=finisher.travel;last_motion=last_stamp
                if last_stamp-last_motion>25:
                    reason='NO_PROGRESS';break
            else:
                reason='RUN_TIMEOUT'
    except (Exception,KeyboardInterrupt) as exc:
        reason=f'{type(exc).__name__}: {exc}'
        print(reason,flush=True)
    finally:
        if observer.active:
            write_json(out/'end.json',dict(sim_stamp=observer.odom_stamp))
            if reason!='FINISHED_STATIONARY':
                evidence=out/'terminal_scans'
                evidence.mkdir()
                for scan in recent_scans:
                    stamp=scan.header.stamp
                    (evidence/f'{stamp.sec}_{stamp.nanosec:09d}.cdr').write_bytes(serialize_message(scan))
            observer.active=False
            try:
                if 'automatic_terminal_release_s' not in result:
                    observer.enable(False)
            except Exception:
                pass
        for key in reversed(procs):
            p=procs[key]
            if p.poll() is None:
                try:
                    os.killpg(p.pid,signal.SIGINT)
                except ProcessLookupError:
                    pass
        end=time.monotonic()+14
        for p in reversed(list(procs.values())):
            try:
                p.wait(timeout=max(.1,end-time.monotonic()))
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGTERM)
        stop_detached_server(world,os.environ['GZ_PARTITION'])
        for log in logs:
            log.close()
        observer.close()
        raw.close()
        timing.close()
        if scorer is not None and observer.rows:
            result['odom_finish_crossings_s']=finisher.crossings
            result['odom_distance_m']=finisher.travel
            result.update(scorer.report(observer.rows,geometry['stop_line_x'],reason))
            cached=[r for r in observer.rows if r['state']=='CACHED_PATH']
            cache_max=max((float(r['speed']) for r in cached),default=0.)
            result['max_cached_speed_request_mps']=cache_max
            if cache_max > .100001:
                result['driving_passed']=False
                result['driving_issues'].append('CACHE_COMMAND_SPEED_LIMIT')
            if a.marking_section=='blind':
                result['marking_section']='blind'
                if cached:
                    result['cache_interval_s']=cached[-1]['odom_stamp']-cached[0]['odom_stamp']
                    result['cache_distance_m']=float(cached[-1]['travel_m'])-float(cached[0]['travel_m'])
                result['driving_passed'] &= ('LANE_TRACK' in result['control_states'] and 'WAIT_LANE_RECOVERY' in result['control_states'] and scorer.minimum_margin>=0.)
            elif a.marking_section:
                from m4_marking_trial import score
                section = score(observer.rows, track, entry, section_exit, traffic=(a.marking_section=='stop'))
                if section['odom_in_section_m'] < length:
                    section['issues'].append('ODOM_DISTANCE_SHORT')
                if result.get('minimum_body_tire_margin_m',-1.) < 0:
                    section['issues'].append('BODY_OUTSIDE_LANE')
                section['paint_continuation_for_forward_camera_m'] = 4.5
                result.update(marking_section=a.marking_section, section=section)
                result['driving_passed'] = (result['driving_passed'] and not section['issues']
                                            and result['successful_enables']==1)
        result.update(reason=reason,wall_s=time.monotonic()-started)
        if signature is not None:
            result['sha256']=signature['sha256']
            try:
                if fingerprint(params,control,out)!=signature:
                    result['driving_issue']='SOURCE_CHANGED_DURING_RUN'
            except (RuntimeError,OSError) as exc:
                result['driving_issue']=str(exc)
        if a.field_course and observer.rows and a.case in ('bend', 'two_laps'):
            # The neighboring road is only scenery. Use the original lane mesh as
            # an independent oracle and require physical passage through each exit.
            exit_station = 46.
            start_station = track.project(spawn_x, spawn_y)[0]
            exits = []
            for line in (out/'route_scores.jsonl').read_text().splitlines():
                row = json.loads(line)
                gate = (exit_station-start_station) % track.total + len(exits)*track.total
                if row['progress_m'] >= gate:
                    exits.append(row)
            release_at = result.get('automatic_terminal_release_s', math.inf)
            interrupted = [r for r in observer.rows
                           if r['odom_stamp'] < release_at and r['state'] in
                           ('WAIT_LANE_RECOVERY','WAIT_REAUTHORIZE','STOPPED')]
            required = 2 if a.case == 'two_laps' else 1
            result['field_exits'] = exits
            result['unexpected_recovery_samples'] = len(interrupted)
            result['section'] = dict(entry_station_m=34.,exit_station_m=48.,issues=[])
            if (len(exits) != required or any(r['footprint_margin_m'] < 0 for r in exits)
                    or interrupted):
                result['driving_passed'] = False
                result['section']['issues'].append('FIELD_EXIT_OR_RECOVERY')
        if a.engineering_probe and result.get('section'):
            result['section']['target_audit'] = 'OBSERVATION_RECORDING_DISABLED'
        if (not a.engineering_probe and (a.marking_section or a.field_course)
                and result.get('section') and (out/'telemetry.jsonl').is_file()):
            from m4_marking_evidence import audit as audit_targets
            write_json(out/'acceptance.json',result)
            mesh=Path('/workspace/gem_simulator/gem_gazebo/models/highbay_track/meshes/highbay_track.dae')
            targets=audit_targets(out, mesh)
            if not targets['matched_targets'] or targets['wrong_corridor_targets'] or targets['unmatched_timestamps']:
                result['section']['issues'].append('TARGET_CORRIDOR_AUDIT')
                result['driving_passed']=False
        result['requires_observation_audit']=not a.engineering_probe
        write_json(out/'acceptance.json',result)
        print('Driving verdict:',result.get('driving_passed',False),reason,flush=True)
        observer.destroy_node()
        rclpy.try_shutdown()
    if not a.engineering_probe and (out/'end.json').exists():
        with (out/'render.log').open('w') as log:
            subprocess.run([sys.executable,SCRIPTS/'m4_lap_media.py','render',out],
                           stdout=log,stderr=subprocess.STDOUT,check=True)
        result=audit_observations(out)
    accepted=result.get('driving_passed') if a.engineering_probe else result.get('passed')
    print(json.dumps(dict(case=a.case,passed=bool(accepted),reason=result['reason'],
                          driving_sha256=result.get('sha256'),result=str(out/'acceptance.json'),
                          observation_issues=result.get('observation_issues',[]))),flush=True)
    if not accepted:
        raise SystemExit(1)


if __name__=='__main__':
    main()
