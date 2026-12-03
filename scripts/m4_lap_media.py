"""Read-only, source-stamped recording and offline composition for Highbay M4."""
import argparse
import bisect
from collections import Counter
import json
import math
from pathlib import Path
import queue
import signal
import sqlite3
import threading
import time

import cv2
import numpy as np


def stamp(m):
    v=m.header.stamp
    return v.sec*1_000_000_000 + (v.nanosec if hasattr(v,'nanosec') else v.nsec)


def unpack(text):
    try: return json.loads(text)
    except (TypeError,ValueError): return text


def fields(s):
    return {v.key:unpack(v.value) for v in s.values}


def record(out):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage, CameraInfo
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Path as RosPath, Odometry
    from gz.transport13 import Node as Gz
    from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
    from gz.msgs10.image_pb2 import Image as GzImage
    from gz.msgs10.pose_v_pb2 import Pose_V
    import os
    if not os.environ.get('GZ_PARTITION'):
        raise RuntimeError('Set GZ_PARTITION to the run world before recording')
    out.mkdir(parents=True,exist_ok=True)
    archive=out/'media_inputs.sqlite3'
    if archive.exists(): raise FileExistsError(archive)
    streams={k:(out/(k+'.jsonl')).open('x',buffering=1) for k in (
        'front_truth','media_objects','media_paths','media_controls','media_odom','media_lane_status','media_actor',
        'media_capture_drops')}
    q=queue.Queue(maxsize=80)
    received=Counter()
    encode_errors=[]
    def write(key,row):
        streams[key].write(json.dumps(row,separators=(',',':'))+'\n')
    def enqueue(m,view):
        ts=stamp(m)
        try:q.put_nowait((m,view,ts))
        except queue.Full:write('media_capture_drops',dict(stamp_ns=ts,view=view,reason='ENCODER_QUEUE_FULL'))
    def writer():
        con=sqlite3.connect(archive)
        con.execute('PRAGMA journal_mode=WAL')
        con.execute('PRAGMA synchronous=NORMAL')
        con.execute('create table frames(view text, stamp integer, jpeg blob, primary key(view,stamp))')
        n=0
        try:
            while True:
                v=q.get()
                if v is None:break
                m,key,ts=v
                try:
                    w,h,step=m.width,m.height,m.step
                    a=np.frombuffer(m.data,np.uint8).reshape(h,step)[:,:w*3].reshape(h,w,3)
                    if key=='debug':
                        if m.encoding=='rgb8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
                        elif m.encoding!='bgr8':raise ValueError('Unexpected debug encoding '+m.encoding)
                    else:
                        pixel=m.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type.values_by_number[m.pixel_format_type].name
                        if pixel=='RGB_INT8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
                        elif pixel!='BGR_INT8':raise ValueError('Unexpected Gazebo encoding '+pixel)
                    ok,jpg=cv2.imencode('.jpg',a,[cv2.IMWRITE_JPEG_QUALITY,88])
                    if not ok:raise ValueError('JPEG encoder failed')
                    con.execute('insert or ignore into frames values(?,?,?)',(key,ts,jpg.tobytes()))
                    n+=1
                    if n%25==0:con.commit()
                    received[key]+=1
                except Exception as e:
                    encode_errors.append(repr(e))
                    write('media_capture_drops',dict(stamp_ns=ts,view=key,reason=repr(e)))
        finally:
            con.commit();con.close()
    worker=threading.Thread(target=writer);worker.start()
    rclpy.init(args=[])
    n=Node('sly_m4_media_recorder')
    gz=Gz();ready=False
    def truth(m):
        labels={10:'person',20:'traffic_cone',30:'stop sign'}
        boxes=[]
        for v in m.annotated_box:
            if v.label in labels:
                b=v.box
                boxes.append(dict(class_name=labels[v.label],label=v.label,xyxy=[
                    b.min_corner.x,b.min_corner.y,b.max_corner.x+1,b.max_corner.y+1]))
        write('front_truth',dict(stamp_ns=stamp(m),width=800,height=600,boxes=boxes))
        received['truth']+=1
    def actor(m):
        for p in m.pose:
            if p.name=='observer_outer_curve':
                write('media_actor',dict(stamp_ns=stamp(m),name=p.name,x=p.position.x,y=p.position.y,z=p.position.z))
                break
    def obj(m):
        write('media_objects',dict(stamp_ns=stamp(m),objects=[dict(class_name=s.name,**fields(s)) for s in m.status]))
        received['objects']+=1
    def ctl(m):
        for s in m.status:
            if s.name=='sly/control':
                write('media_controls',dict(stamp_ns=stamp(m),**fields(s)));received['control']+=1
    def lane(m):
        for s in m.status:
            if s.name=='sly/lane/vision':
                f=fields(s)
                write('media_lane_status',dict(stamp_ns=stamp(m),mode=f.get('observation_mode','unknown'),reason=s.message,
                    selected=f.get('selected',[])))
    def path(m):
        write('media_paths',dict(stamp_ns=stamp(m),frame=m.header.frame_id,
              xy=[[p.pose.position.x,p.pose.position.y] for p in m.poses]))
        received['path']+=1
    def odom(m):
        a=m.pose.pose.position;q=m.pose.pose.orientation
        write('media_odom',dict(stamp_ns=stamp(m),xyz=[a.x,a.y,a.z],q=[q.x,q.y,q.z,q.w]))
    def info(m):
        if not received['info']:
            (out/'media_info.json').write_text(json.dumps(dict(width=m.width,height=m.height,k=list(m.k),d=list(m.d),
                frame=m.header.frame_id,stamp_ns=stamp(m)),indent=2))
        received['info']+=1
    gz.subscribe(GzImage,'/camera/image_raw',lambda m:enqueue(m,'front'))
    gz.subscribe(GzImage,'/sly/record/chase',lambda m:enqueue(m,'chase'))
    gz.subscribe(AnnotatedAxisAligned2DBox_V,'/sly/m4/front_truth',truth)
    gz.subscribe(Pose_V,'/world/highbay_testbed/pose/info',actor)
    for typ,topic,fn,qos in [
        (RosImage,'/sly/lane/debug_image',lambda m:enqueue(m,'debug'),qos_profile_sensor_data),
        (CameraInfo,'/camera/camera_info',info,qos_profile_sensor_data),
        (RosPath,'/sly/lane/local_path',path,10),(DiagnosticArray,'/sly/objects/observations',obj,10),
        (DiagnosticArray,'/sly/control/status',ctl,10),(DiagnosticArray,'/sly/lane/status',lane,10),
        (Odometry,'/odom',odom,qos_profile_sensor_data)]:
        n.create_subscription(typ,topic,fn,qos)
    done=threading.Event()
    def finish(*_):done.set()
    signal.signal(signal.SIGINT,finish);signal.signal(signal.SIGTERM,finish)
    try:
        while not done.is_set():
            rclpy.spin_once(n,timeout_sec=.06)
            if not ready and all(received[k] for k in ('front','chase','debug','truth','objects','path','control','info')):
                (out/'media_ready.json').write_text(json.dumps(dict(received=dict(received)),indent=2))
                ready=True
    finally:
        for topic in ('/camera/image_raw','/sly/record/chase','/sly/m4/front_truth','/world/highbay_testbed/pose/info'):
            gz.unsubscribe(topic)
        q.put(None);worker.join()
        for f in streams.values():f.close()
        (out/'media_capture.json').write_text(json.dumps(dict(received=dict(received),
                encode_errors=encode_errors[:10],ready=ready),indent=2))
        n.destroy_node();rclpy.try_shutdown()


def read_rows(f):
    return [json.loads(l) for l in f.open() if l.strip()] if f.exists() else []


def nearest(times, t, tol):
    i=bisect.bisect_left(times,t)
    options=times[max(0,i-1):i+1]
    s=min(options,key=lambda s: abs(s-t),default=None)
    return s if s is not None and abs(t-s)<=tol else None


def rotation(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def chase_points(base_xyz, t_source, t_chase, odom, odom_ts):
    t0=nearest(odom_ts,t_source,60_000_000);t1=nearest(odom_ts,t_chase,60_000_000)
    if t0 is None or t1 is None:return []
    a,b=odom[t0],odom[t1]
    pts=np.asarray(base_xyz)
    # Move source-frame points through the odometry frame into chase exposure coordinates.
    pts=(pts@rotation(a['q']).T+np.array(a['xyz'])-np.array(b['xyz']))@rotation(b['q'])
    pts-=np.array([-5.5,0,3.8])
    c,s=math.cos(.48),math.sin(.48)
    pts=pts@np.array([[c,0,s],[0,1,0],[-s,0,c]])
    x,y,z=pts.T
    f=960/(2*math.tan(1.25/2))
    return [[int(round(480-f*Y/X)),int(round(270-f*Z/X))] for X,Y,Z in zip(x,y,z) if X>.15]


def rgb_boundary(uv,k):
    out=[]
    for u,v in uv:
        denom=(v-k[5])/k[4]
        if denom<=0:continue
        rng=1.636/denom
        if rng>.15 and rng<30:out.append([.394+rng,-(u-k[2])/k[0]*rng,-.446])
    return out


def paint_points(img,pts,color):
    if len(pts)>1:cv2.polylines(img,[np.asarray(pts,dtype='int32')],False,color,2,cv2.LINE_AA)


def fit(img,w,h):
    scale=min(w/img.shape[1],h/img.shape[0])
    dim=tuple(int(round(scale*v)) for v in (img.shape[1],img.shape[0]))
    small=cv2.resize(img,dim)
    blank=np.full((h,w,3),17,np.uint8)
    x,y=(w-dim[0])//2,(h-dim[1])//2
    blank[y:y+dim[1],x:x+dim[0]]=small
    return blank


def render(out,fps):
    con=sqlite3.connect(f'file:{out}/media_inputs.sqlite3?mode=ro',uri=True)
    def times(v):
        return [row[0] for row in con.execute('select stamp from frames where view=? order by stamp',(v,))]
    def frame(v,s):
        buf=con.execute('select jpeg from frames where view=? and stamp=?',(v,s)).fetchone()
        return cv2.imdecode(np.frombuffer(buf[0],np.uint8),1)
    def mapped(name):
        return {int(r['stamp_ns']):r for r in read_rows(out/(name+'.jsonl'))}
    front,debug,chase=times('front'),set(times('debug')),times('chase')
    if not front or not chase:raise RuntimeError('Missing actual front/chase camera images')
    obs,path,lane,ctl,odom=[mapped(k) for k in ('media_objects','media_paths','media_lane_status','media_controls','media_odom')]
    ot=sorted(odom);ct=sorted(ctl)
    active=[t for t in ct if str(ctl[t].get('enabled','')).lower()=='true']
    start=max(front[0],chase[0],min(active) if active else 0)
    end=min(front[-1],chase[-1],max(active) if active else max(front[-1],chase[-1]))
    interval_source='control enabled' if active else 'available sensor overlap'
    arm,finish=out/'armed.json',out/'end.json'
    if arm.exists() and finish.exists():
        # Include the final stopped state even when the fault or finish also disarms the adapter.
        start=round(json.loads(arm.read_text())['sim_stamp']*1e9)
        end=round(json.loads(finish.read_text())['sim_stamp']*1e9)
        interval_source='scorer arm to final measured odometry'
    all_front=set(front)
    best=sorted(all_front & debug & obs.keys())
    debug_only=sorted(all_front & debug)
    objects_only=sorted(all_front & obs.keys())
    intr=json.loads((out/'media_info.json').read_text());k=intr['k']
    trace={}
    trace_file=out/'lane_trace.jsonl'
    if trace_file.exists():
        with trace_file.open() as f:
            for line in f:
                r=json.loads(line)
                control=r.get('control',{})
                sides=[r.get(key) or [] for key in ('left','right')]
                mode=control.get('observation_mode','')
                if mode.startswith('single_'):
                    # In a single-side mode the detector's paired-boundary arrays are empty.
                    # The metric controller records the one actual observed candidate ID.
                    sides=[[],[]]
                    identity=control.get('observed_id')
                    candidate=next((a for a in r.get('candidates',[]) if identity is not None and a['id']==identity),None)
                    side=mode.split('_')[1]
                    if candidate and side in ('left','right'):
                        sides[0 if side=='left' else 1]=candidate.get('points',[])
                elif mode=='predicted_cached_path':
                    sides=[[],[]]
                trace[r['stamp_ns']]=([np.asarray(side,dtype='float32') for side in sides],
                    control.get('target_rear_m') if control.get('valid') else None)
    counts=Counter();max_dt_ms=0.;previous=[None,None];frames=0
    def writer(name,size):
        w=cv2.VideoWriter(str(out/(name+'.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),fps,size)
        if not w.isOpened():raise RuntimeError('Cannot open '+name+' output')
        return w
    writers=[writer('first_person',(800,650)),writer('third_person',(960,590))]
    try:
        with (out/'media_timestamps.jsonl').open('w') as log:
            for idx in range(1+int((end-start)*fps/1e9)):
                target=start+round(idx*1e9/fps)
                tol=round(.5e9/fps)
                tolerance_chase=round(.65e9/fps)
                front_candidates=front[bisect.bisect_left(front,target-tol):bisect.bisect_right(front,target+tol)]
                chase_candidates=chase[bisect.bisect_left(chase,target-tolerance_chase):
                                       bisect.bisect_right(chase,target+tolerance_chase)]
                # Prefer new chase exposures. Score the jointly feasible images, preserving
                # source-time identity of all front layers and bounded inter-camera skew.
                pairs=[(int(b==previous[1]),int(a not in obs)+int(a not in debug and a not in trace),
                        abs(b-target),int(a not in debug),abs(a-target),a,b)
                       for a in front_candidates for b in chase_candidates if abs(a-b)<=tolerance_chase
                       and (previous[1] is None or b>=previous[1])]
                if pairs:
                    *_,ts,tc=min(pairs)
                else:
                    ts=next((ss for source in (best,debug_only,objects_only,front) if
                             (ss:=nearest(source,target,tol)) is not None),None)
                    tc=nearest(chase,ts if ts is not None else target,tolerance_chase)
                if tc is not None and ts is not None:
                    max_dt_ms=max(max_dt_ms,abs(tc-ts)/1e6)
                missing=[]
                front_lane_source=None
                if ts is None:
                    first=np.zeros((600,800,3),np.uint8)
                    missing+=['front'];mode='NO FRONT FRAME'
                else:
                    first=frame('debug' if ts in debug else 'front',ts)
                    front_lane_source='live_debug' if ts in debug else None
                    if ts in trace:
                        sides,pp=trace[ts]
                        # Mark the actually selected single side on the front camera, too.
                        for points,color in zip(sides,((35,225,80),(40,185,255))):
                            paint_points(first,np.rint(points),color)
                        if ts not in debug:
                            metric=path.get(ts,{})
                            def screen(x,y):
                                z=x-1.264
                                return [int(round(k[2]-k[0]*y/z)),int(round(k[5]+k[4]*1.636/z))] if z>.15 else None
                            if metric.get('frame')=='sly_rear_axle_ground':
                                pts=[screen(x,y) for x,y in metric['xy']]
                                paint_points(first,[pt for pt in pts if pt is not None],(245,55,240))
                                if pp is not None and (pp_uv:=screen(*pp)) is not None:
                                    cv2.circle(first,tuple(pp_uv),7,(245,55,240),2,cv2.LINE_AA)
                            front_lane_source='same_stamp_lane_trace'
                    if front_lane_source is None:missing+=['lane_overlay']
                    if ts not in obs:missing+=['object_observation']
                    mode=lane.get(ts,{}).get('mode','mode unavailable')
                    for o in obs.get(ts,{}).get('objects',[]):
                        xy=o.get('xyxy')
                        if not isinstance(xy,list) or len(xy)!=4:continue
                        name=o['class_name']
                        color={'stop sign':(35,160,255),'person':(250,180,65),'traffic_cone':(180,85,245)}.get(name,(200,190,130))
                        x,y,r,b=list(map(round,xy));cv2.rectangle(first,(x,y),(r,b),color,2)
                        ran=o.get('forward_m');conf=o.get('confidence')
                        label=name+(f' {conf:.2f}' if isinstance(conf,(float,int)) else '')
                        if o.get('valid') is True and isinstance(ran,(float,int)):label+=f' {ran:.1f}m'
                        cv2.putText(first,label,(max(0,min(x,670)),max(18,y-4)),0,.5,color,1,cv2.LINE_AA)
                if tc is None:
                    third=np.zeros((540,960,3),np.uint8);missing+=['chase']
                else: third=frame('chase',tc)
                drawn=[]
                if ts is not None and tc is not None and ts in path and path[ts]['frame']=='sly_rear_axle_ground':
                    center=[[float(x)-.87,float(y),-.446] for x,y in path[ts]['xy']]
                    if center:
                        points=chase_points(center,ts,tc,odom,ot)
                        paint_points(third,points,(245,55,240))
                        if len(points)>1:drawn.append('center')
                    bounds,pp=trace.get(ts,([[],[]],None))
                    if pp is not None and len(pp)==2 and np.isfinite(pp).all():
                        target_img=chase_points([[pp[0]-.87,pp[1],-.446]],ts,tc,odom,ot)
                        if target_img and 0<=target_img[0][0]<960 and 0<=target_img[0][1]<540:
                            px=tuple(target_img[0])
                            cv2.drawMarker(third,px,(255,255,255),cv2.MARKER_CROSS,15,2,cv2.LINE_AA)
                            cv2.circle(third,px,8,(245,55,240),2,cv2.LINE_AA)
                            drawn.append('pp_target')
                    for key,uv,color in zip(('left','right'),bounds,((35,225,80),(40,185,255))):
                        lines=rgb_boundary(uv,k)
                        points=chase_points(lines,ts,tc,odom,ot) if lines else []
                        if points:paint_points(third,points,color);drawn.append(key)
                if 'center' not in drawn:missing+=['chase_metric_center']
                if 'pp_target' not in drawn:missing+=['chase_pp_target']
                pip=fit(first,256,192)
                third[345:537,700:956]=pip
                cv2.rectangle(third,(699,344),(956,537),(220,220,220),1)
                cts=nearest(ct,target,120_000_000)
                state=ctl[cts].get('state','unavailable') if cts is not None else 'unavailable'
                reason=str(ctl[cts].get('reason','')) if cts is not None else ''
                line=f'{(target-start)/1e9:.1f} s    {state}    {mode}    {reason}'
                for i,(im,name) in enumerate(((first,'Front RGB'),(third,'Chase camera'))):
                    canvas=cv2.copyMakeBorder(im,0,50,0,0,cv2.BORDER_CONSTANT,value=(19,19,19))
                    cv2.putText(canvas,name+'   '+line,(8,im.shape[0]+19),0,.52,(238,238,238),1,cv2.LINE_AA)
                    detail=('Missing: '+', '.join(missing)) if missing else 'Source-matched lane and object observations'
                    cv2.putText(canvas,detail,(8,im.shape[0]+40),0,.44,(185,190,199),1,cv2.LINE_AA)
                    writers[i].write(canvas)
                duplicates=[k for k,a,b in zip(('front','chase'),(ts,tc),previous) if a is not None and a==b]
                previous=[ts,tc];counts.update(missing);counts.update('repeat_'+k for k in duplicates)
                log.write(json.dumps(dict(target_ns=target,front_ns=ts,chase_ns=tc,lane_ns=ts if front_lane_source else None,front_lane_source=front_lane_source,
                    objects_ns=ts if ts in obs else None,path_ns=ts if ts in path else None,missing=missing,
                    repeated_views=duplicates,chase_projection=drawn))+'\n')
                frames+=1
    finally:
        for w in writers:w.release()
        con.close()
    def cadence(values):
        times=sorted(t for t in values if start<=t<=end)
        if len(times)<2:return dict(count=len(times))
        gaps=np.diff(times)/1e6
        i=int(np.argmax(gaps))
        return dict(count=len(times),median_ms=float(np.median(gaps)),p95_ms=float(np.percentile(gaps,95)),
                    max_ms=float(gaps[i]),largest_gap_ns=times[i:i+2])
    summary=dict(frames=frames,fps=fps,start_ns=start,end_ns=end,start_source=interval_source,
        source_intervals={name:cadence(values) for name,values in [('front',front),('chase',chase),('lane',debug),('objects',obs.keys())]},
        source_counts={'front':len(front),'chase':len(chase),'lane_debug':len(debug),'object_observation':len(obs)},
        max_front_chase_delta_ms=max_dt_ms,missing_counts=counts,
        encoder_queue_drops=len(read_rows(out/'media_capture_drops.jsonl')),
        synchronization='Per-frame image/box/lane joins use identical RGB stamp. Gray footer identifies missing components; chase uses bounded nearest image and odometry alignment.')
    (out/'media_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['record','render'])
    p.add_argument('out',type=Path)
    p.add_argument('--fps',type=int,default=10)
    a=p.parse_args()
    if a.fps<1 or a.fps>30:p.error('--fps must be between 1 and 30')
    cv2.setNumThreads(1)
    if a.action=='record':record(a.out)
    else:render(a.out,a.fps)

