#!/usr/bin/env python3
"""Replay RGB detections and nearby PointCloud2 messages without publishing to ROS."""
import argparse
import bisect
import json
import sqlite3
import struct
from collections import Counter
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from sly_lane_following.stop_range import project_cloud, select_face


def index_messages(db, name):
    rows = db.execute("SELECT id,substr(data,1,12) FROM messages WHERE topic_id="
                      "(SELECT id FROM topics WHERE name=?) ORDER BY timestamp", (name,))
    ids, stamps = [], []
    for key, header in rows:
        if header[:2] != b'\x00\x01':
            raise ValueError('Expected ROS 2 CDR little-endian header')
        sec, nsec = struct.unpack_from('<iI',header,4)
        ids.append(key)
        stamps.append(sec*10**9+nsec)
    return ids, stamps


def message(db, key, cls):
    return deserialize_message(db.execute('SELECT data FROM messages WHERE id=?',(key,)).fetchone()[0],cls)


def overlay(raw, cloud, box, selected, status):
    full=raw.copy()
    colors=cv2.applyColorMap(np.uint8(255*np.clip(cloud.depth / 30.,0,1)).reshape(-1,1),
                             cv2.COLORMAP_TURBO).reshape(-1,3)
    pixels=np.rint(cloud.uv).astype(int)
    h,w=raw.shape[:2]
    inside=(pixels[:,0]>=0)&(pixels[:,0]<w)&(pixels[:,1]>=0)&(pixels[:,1]<h)
    pix=pixels[inside]
    full[pix[:,1],pix[:,0]]=colors[inside]
    chosen=raw.copy()
    a,b,c,d=map(int,box)
    cv2.rectangle(chosen,(a,b),(c,d),(255,230,60),1)
    for x,y in pixels[selected]:
        cv2.circle(chosen,(x,y),1,(0,250,60),-1)
    title=f"{status['reason']}  {status['support']} pts"
    if status['valid']:
        title+=f"  base x {status['forward_m']:.2f} m  delta {status['point_age_ms']:+.1f} ms"
    panels=[]
    for name,img in [('Raw RGB',raw),('All projected returns (colour by depth)',full),(title,chosen)]:
        # Show the context and a separate zoom with readable sparse support.
        pane=cv2.resize(img,(576,360))
        cv2.rectangle(pane,(0,0),(576,28),(22,22,22),-1)
        cv2.putText(pane,name,(6,19),cv2.FONT_HERSHEY_SIMPLEX,.47,(255,255,255),1,cv2.LINE_AA)
        cx,cy=(a+c)//2,(b+d)//2
        side=int(max(28,c-a,d-b)*1.85)
        crop=img[max(0,cy-side//2):min(h,cy+side//2+1),max(0,cx-side//2):min(w,cx+side//2+1)]
        zoom=cv2.resize(crop,(192,192),interpolation=cv2.INTER_NEAREST)
        pane[-192:,:192] = zoom
        panels.append(pane)
    return np.hstack(panels)


def audit_review_scan(cloud, row):
    """Manual-review aid for this one e4 collection only. Crop XYZ without an image box.

    In the inspected front encounter the vehicle approaches a right-hand
    retroreflective board. On the return it sees the left-hand back panel.
    This crop and the encounter times are never used by the detector.
    """
    if cloud.reflectivity is None:
        return None
    x,y,z=cloud.base_xyz.T
    front=row['t_s'] < 100
    side=((y>-4)&(y<0)) if front else ((y>0)&(y<8))
    plausible=(x>2)&(x<35)&side&(z>.35)&(z<2.25)&(cloud.reflectivity>100)
    ordered=np.flatnonzero(plausible)
    ordered=ordered[np.argsort(x[ordered])]
    groups=np.split(ordered,np.flatnonzero(np.diff(x[ordered])>.35)+1)
    groups=[g for g in groups if len(g)>=3]
    audit=dict(frame=row['frame'],t_s=row['t_s'],fusion_reason=row['reason'],
               fusion_x_m=row['forward_m'],reflective_groups=len(groups))
    if len(groups)==1:
        group=groups[0]
        xyz=np.median(cloud.base_xyz[group],axis=0)
        box=np.array(row['xyxy']).reshape(2,2)
        center=np.median(cloud.uv[group],axis=0)
        audit.update(reference_base_xyz_m=xyz.tolist(),reference_points=len(group),
                     xyz_span_m=np.ptp(cloud.base_xyz[group],axis=0).tolist(),
                     median_projected_minus_box_center_px=(center-box.mean(axis=0)).tolist(),
                     dx_m=(row['forward_m']-float(xyz[0]) if row['valid'] else None),
                     dy_m=(row['lateral_m']-float(xyz[1]) if row['valid'] else None))
    return audit


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('detections',type=Path,help='JSONL, frame / stamp_ns / detections[{class_name,xyxy}]')
    parser.add_argument('output',type=Path)
    parser.add_argument('--review-seconds',type=float,nargs='*',default=[])
    args=parser.parse_args()
    folder=args.output;folder.mkdir(parents=True,exist_ok=True)
    images_dir=folder/'overlays';images_dir.mkdir(exist_ok=True)
    db=sqlite3.connect(next(args.bag.glob('*.db3')).resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    image_keys, image_ns=index_messages(db,'/oak/rgb/image_raw')
    info_keys, info_ns=index_messages(db,'/oak/rgb/camera_info')
    point_keys, point_ns=index_messages(db,'/ouster/points')
    info_by_stamp=dict(zip(info_ns,info_keys))
    @lru_cache(maxsize=4)
    def scan(i, calib):
        # Include intrinsic calibration in the cache key so a changed zoom/calibration
        # cannot reuse projections silently. All frames in the released bag are fixed.
        k,d,model,w,h,frame = calib
        ci=CameraInfo();ci.k=list(k);ci.d=list(d);ci.distortion_model=model
        ci.width=w;ci.height=h;ci.header.frame_id=frame
        return project_cloud(message(db,point_keys[i],PointCloud2),ci,'e4')

    bridge=CvBridge()
    last_seen=None
    counts=Counter()
    records=[]
    candidates=[]
    for line in args.detections.open():
        rec=json.loads(line)
        i,t=rec['frame'],rec['stamp_ns']
        if image_ns[i]!=t:
            raise ValueError(f'RGB header mismatch at {i}')
        secs=(t-image_ns[0])*1e-9
        boxes=[obj for obj in rec['detections'] if obj['class_name']=='stop sign']
        if not boxes:
            records.append(dict(frame=i,t_s=secs,stamp_ns=t,reason='NO_RGB_STOP_DETECTION',valid=False))
            counts['NO_RGB_STOP_DETECTION']+=1
            continue
        raw=bridge.imgmsg_to_cv2(message(db,image_keys[i],Image),'bgr8')
        ci=message(db,info_by_stamp[t],CameraInfo)
        calib=(tuple(ci.k),tuple(ci.d),ci.distortion_model,ci.width,ci.height,ci.header.frame_id)
        j=bisect.bisect_right(point_ns,t)
        # Scan stamp is at the estimated start. Search adjacent scan intervals;
        # choose the one with points closest in acquisition time inside this box.
        indices=[k for k in range(max(0,j-2),min(len(point_ns),j+1)) if abs(point_ns[k]-t)<176_000_000]
        for det in boxes:
            box=det['xyxy']
            tests=[]
            for k in indices:
                cloud=scan(k,calib)
                row,sel=select_face(cloud,box,t,bgr=raw)
                if row['valid']:
                    delta=abs(row['point_age_ms'])
                else:
                    xmin,ymin,xmax,ymax=box
                    xx,yy=cloud.uv.T
                    roi=(xx>=xmin)&(xx<=xmax)&(yy>=ymin)&(yy<=ymax)
                    diff=(cloud.scan_stamp_ns-t)+cloud.offset_ns[roi]
                    delta=abs(float(np.median(diff)))/1e6 if len(diff) else abs(point_ns[k]+50_000_000-t)/1e6
                tests.append((delta,k,row,sel))
            row=dict(valid=False,reason='NO_PAIRED_SCAN',support=0)
            k=None
            if tests:
                _,k,row,sel=min(tests,key=lambda item:item[0])
            row=dict(row,frame=i,stamp_ns=t,t_s=secs,xyxy=box,
                     confidence=det['confidence'],scan_index=k,
                     scan_stamp_ns=point_ns[k] if k is not None else None)
            row['confirmed']=False
            # Distinct scans are required; independent 30Hz RGB frames may reuse a scan.
            if row['valid']:
                if last_seen:
                    prev_t,prev_k,px,py,streak=last_seen
                    gap=(t-prev_t)*1e-9
                    distance=np.hypot(row['forward_m']-px,row['lateral_m']-py)
                    consistent=0<=gap<=.4 and distance <=.45+4*gap
                    streak=streak+int(prev_k!=k) if consistent else 1
                else:streak=1
                last_seen=(t,k,row['forward_m'],row['lateral_m'],streak)
                row['confirmed']=streak>=3
            records.append(row)
            counts[row['reason']]+=1
            if k is not None:
                candidates.append((i,k,calib,box,row))
    out=folder/'ranges.jsonl'
    with out.open('w') as stream:
        for r in records:stream.write(json.dumps(r,allow_nan=False)+'\n')
    good=[r for r in records if r['valid']]
    stable=[r for r in good if r['confirmed']]
    report=dict(frames=len(set(r['frame'] for r in records)),counts=counts,
                valid_detections=len(good),confirmed_detections=len(stable),
                first_confirmed=stable[0] if stable else None,
                forward_m_span=[min(r['forward_m'] for r in good),max(r['forward_m'] for r in good)] if good else None,
                note='Signed forward/lateral centre in base_link; geometric agreement only, no surveyed range truth.')
    if candidates:
        if args.review_seconds:
            chosen=[min(candidates,key=lambda c:abs(c[4]['t_s']-s)) for s in args.review_seconds]
        else:
            valid=[c for c in candidates if c[4].get('confirmed')]
            pool=sorted(valid,key=lambda c:c[4]['forward_m']) if valid else candidates
            chosen=[pool[int(x*(len(pool)-1))] for x in (.12,.5,.88)]
        audit=[]
        for i,k,calib,box,row in chosen:
            cloud=scan(k,calib)
            audit.append(audit_review_scan(cloud,row))
            img=bridge.imgmsg_to_cv2(message(db,image_keys[i],Image),'bgr8')
            _,sel=select_face(cloud,box,image_ns[i],bgr=img)
            cv2.imwrite(str(images_dir/f"{row['t_s']:08.3f}_f{i}.jpg"), overlay(img,cloud,box,sel,row))
        (folder/'independent_xyz_audit.json').write_text(json.dumps(audit,indent=2,allow_nan=False))
    (folder/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps(report,indent=2,allow_nan=False))

if __name__=='__main__':main()

