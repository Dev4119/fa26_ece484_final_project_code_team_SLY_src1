#!/usr/bin/env python3
"""Replay the actual LaneNode on exact-stamp RGB/CameraInfo pairs, one model per process."""
import argparse
import hashlib
import inspect
import json
import sqlite3
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from sly_lane_following.node import LaneNode, stamp_ns
from sly_lane_following.geometry import smooth_boundary


def rows(db, topic):
    return db.execute('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                      'WHERE t.name=? ORDER BY m.timestamp,m.id', (topic,))


def support(corridor, candidates, camera):
    result = {}
    if not corridor.widths:
        return result
    width = float(np.median(corridor.widths))
    for role, identity in corridor.ids.items():
        c = next((c for c in candidates if c['id'] == identity), None)
        if c is None:
            continue
        try:
            p = corridor.boundary(c['points'], camera)
            q, tangent = smooth_boundary(corridor.single_boundary_window(p,width))
            side = -1 if role == 'left' else 1
            center = q + side*width/2*np.c_[-tangent[:,1],tangent[:,0]]
            radii = np.linalg.norm(center,axis=1)
            result[role] = dict(id=identity, nearest_x=float(p[:,0].min()),
                min_radius=float(radii.min()), max_radius=float(radii.max()),
                accepts_endpoint=bool(corridor.single_target_allowed(center)), score=c['score'])
        except ValueError as exc:
            result[role] = dict(id=identity,error=str(exc))
    return result


def label(image, text, position, color=(245,245,245)):
    cv2.putText(image,text,position,cv2.FONT_HERSHEY_SIMPLEX,.51,color,1,cv2.LINE_AA)


def draw_evidence(node,ci,candidates,control,row,mask,foot):
    """Use actual runtime outputs; keep the pixel preview separate from the accepted metric path."""
    img=cv2.remap(node.last_decoded,*node.detector.maps,cv2.INTER_LINEAR)
    img[mask>0]=(img[mask>0].astype(float)*.46+np.array([215,220,239])*.54).astype(np.uint8)
    sides={side['id']:role for role,side in foot.get('sides',{}).items() if side['id'] is not None}
    for b in candidates:
        pts=np.rint(b['points']).astype(np.int32)
        role=sides.get(b['id'])
        color={'left':(87,216,127),'right':(76,188,255)}.get(role,(206,174,104))
        cv2.polylines(img,[pts],False,color,3 if role else 1,cv2.LINE_AA)
        pt=tuple(np.clip(pts[-1],[6,76],[img.shape[1]-62,img.shape[0]-10]))
        cv2.putText(img,(role[0].upper() if role else '#')+str(b['id']),pt,cv2.FONT_HERSHEY_SIMPLEX,.48,(12,12,12),3,cv2.LINE_AA)
        cv2.putText(img,(role[0].upper() if role else '#')+str(b['id']),pt,cv2.FONT_HERSHEY_SIMPLEX,.48,color,1,cv2.LINE_AA)
    cv2.rectangle(img,(0,0),(img.shape[1],65),(24,27,30),-1)
    label(img,row['reason']+'    |    '+row['mode'],(10,23))
    target='no accepted target'
    if control['valid']:
        p=node.servo.projector.image(control['metric_path'],dict(K=list(ci.k)))
        cv2.polylines(img,[np.rint(p).astype(np.int32)],False,(229,86,228),3,cv2.LINE_AA)
        x,y=control['target_pixel']
        tx,ty=row['target']
        target=f'target x {tx:.2f}, y {ty:+.2f} m'
        if 0<=x<img.shape[1] and 65<y<img.shape[0]:
            cv2.circle(img,(round(x),round(y)),8,(229,86,228),2,cv2.LINE_AA)
        else:
            target+=' (outside image)'
    label(img,target+f"    |    request {row['speed']:.2f} m/s",(10,49))
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag',type=Path)
    ap.add_argument('out',type=Path)
    ap.add_argument('model',choices=('night','v3'))
    ap.add_argument('--diagnostics',action='store_true')
    ap.add_argument('--evidence-video',action='store_true',help='render current mask, confirmed roles and accepted metric path')
    ap.add_argument('--limit',type=int)
    ap.add_argument('--config-dir',type=Path,default=Path('src/sly_lane_following/config'))
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    name = args.model + ('_diag' if args.diagnostics else '')
    cfg = args.config_dir / ('real_enet_night.yaml' if args.model == 'night' else 'real_enet.yaml')
    ctl = args.config_dir / 'e4_pure_pursuit.yaml'
    params=['--ros-args','-p','use_sim_time:=true','-p','reliable_input:=false',
            '-p','config:='+str(cfg.resolve()),'-p','control_config:='+str(ctl.resolve())]
    if args.diagnostics:
        params += ['-p','footprint_diagnostics:=true']
    rclpy.init(args=params)
    cv2.setNumThreads(1)
    node=LaneNode()
    db=sqlite3.connect(next(args.bag.glob('*.db3')).resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    infos={}
    for (payload,) in rows(db,'/oak/rgb/camera_info'):
        ci=deserialize_message(payload,CameraInfo)
        infos[stamp_ns(ci.header)] = ci
    source=Path(inspect.getfile(LaneNode))
    files=[source, cfg, ctl, Path(node.config['enet_checkpoint'])]
    provenance=dict(model=args.model,config_hashes={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
                    drive_module_sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in source.parent.glob('*.py')},
                    clock='image acquisition stamp, one tick per exact CameraInfo/RGB pair',
                    motion='no injected odometry or speed', manual_resets=0)
    (args.out/(name+'_provenance.json')).write_text(json.dumps(provenance,indent=2))
    last_mask = []
    if args.evidence_video:
        if not args.diagnostics:
            raise ValueError('Evidence video requires the passive diagnostic observations')
        original_mask=node.detector.mask
        def observe_mask(image):
            mask=original_mask(image)
            last_mask[:]=[mask.copy()]
            return mask
        node.detector.mask=observe_mask
    published=[]
    # Capture the final publish arguments of the node. No command enters a vehicle interface.
    node.publish=lambda r,h,d: published.append((r,h,d))
    writer=None
    start=None
    with (args.out/(name+'.jsonl')).open('w',buffering=1) as output:
        try:
            for i,(payload,) in enumerate(rows(db,'/oak/rgb/image_raw')):
                if args.limit and i>=args.limit:
                    break
                im=deserialize_message(payload,Image)
                ns=stamp_ns(im.header)
                if start is None:
                    start=ns
                ci=infos[ns]
                t=(ns-start)*1.e-9
                clock=node.get_clock()
                clock.set_ros_time_override(Time(nanoseconds=ns))
                node.on_info(ci)
                node.on_image(im)
                node.tick()
                if len(published)!=1:
                    raise RuntimeError(f'Expected one publication at {i}, received {len(published)}')
                r,h,debug=published.pop()
                c=r['control']
                candidates=r['candidates']
                camera=dict(K=list(ci.k))
                corridor=node.servo.corridor
                row=dict(i=i,t=t,stamp_ns=ns,valid=c['valid'],vision=r['vision_valid'],pixel_reason=r['reason'],
                    reason=c['reason'],path=c['metric_path'],steering=c['steering_angle'],speed=c['speed'],
                    target=c.get('target_rear_m'),mode=c.get('observation_mode','invalid'),selected=r['selected'],
                    roles=dict(corridor.ids),observed=c.get('observed_id'),latched=corridor.latched,
                    candidates=[{k:b[k] for k in ('id','score','y_min','y_max')} for b in candidates])
                row['epoch']=getattr(corridor,'epoch',0)
                row['selection']=c.get('selection')
                row['offers']=getattr(corridor,'last_candidates',{})
                if 20.88<t<21.12 or (args.model=='night' and c['valid'] and i%15==0):
                    row['support']=support(corridor,candidates,camera)
                    row['rejected']=r['rejected_pairs']
                if args.diagnostics:
                    row['footprint']=getattr(node,'last_footprint',None)
                output.write(json.dumps(row,allow_nan=False)+'\n')
                if args.evidence_video:
                    debug=draw_evidence(node,ci,candidates,c,row,last_mask.pop(),row['footprint'])
                if args.evidence_video:
                    if writer is None:
                        writer=cv2.VideoWriter(str(args.out/(name+'_frames.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),30,(768,512))
                        if not writer.isOpened():
                            raise RuntimeError('video open failed')
                    panel=cv2.resize(debug,(768,480))
                    panel=cv2.copyMakeBorder(panel,0,32,0,0,cv2.BORDER_CONSTANT)
                    label(panel,f'{args.model}   {t:7.3f} s    {row["mode"]}    steer {row["steering"]:+.3f} rad',(12,502))
                    writer.write(panel)
                    if i in (0,30,150,300,336,420,465,500,550,590,620,626,627,628,629,630,650,802,1100,1970,3260,3385):
                        cv2.imwrite(str(args.out/(f'{name}_{i:04d}.jpg')), panel)
                    if i%500==0:
                        print(name,i,f'{t:.3f}',flush=True)
        finally:
            if writer: writer.release()
            node.destroy_node()
            db.close()
            rclpy.shutdown()


if __name__=='__main__':
    main()
