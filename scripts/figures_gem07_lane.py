#!/usr/bin/env python3
"""Figures from the actual replay outputs and time-matched archived alternative, without resetting the lane node."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
import yaml
from sly_lane_following.geometry import GroundProjector
from sly_lane_following.core import camera_maps
from report_gem07_lane import read

W,H=448,280
def text(img,s,y,size=.49,color=(224,225,220)):
    cv2.putText(img,s,(10,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)

def box(img,title,subtitle):
    p=np.full((H+56,W,3),24,np.uint8)
    p[:H]=cv2.resize(img,(W,H),interpolation=cv2.INTER_AREA)
    text(p,title,H+20)
    text(p,subtitle,H+43,.43)
    return p

def shot(video,index):
    video.set(cv2.CAP_PROP_POS_FRAMES,index)
    ok,img=video.read()
    if not ok:raise ValueError(index)
    return img[:480]

def archived(image,record,projector,camera):
    rgb=image.copy()
    c=record['new']
    roles=record['geometry_ids']
    for b in record['candidates']:
        col=(210,176,90)
        if b['id']==roles.get('left'): col=(80,210,125)
        if b['id']==roles.get('right'): col=(65,180,240)
        cv2.polylines(rgb,[np.rint(b['points']).astype(np.int32)],False,col,2)
    if c['valid']:
        pts=projector.image(c['metric_path'],camera)
        cv2.polylines(rgb,[np.rint(pts).astype(np.int32)],False,(229,86,228),3,cv2.LINE_AA)
    return rgb

def main():
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    p.add_argument('project',type=Path)
    a=p.parse_args();out=a.output
    models=[read(out/(n+'.jsonl')) for n in ('v3','night')]
    old=read(a.project/'results/near_priority_v1/full_v3.jsonl')
    camera=json.loads((a.project/'results/stage2/reference/camera.json').read_text())
    g=GroundProjector(yaml.safe_load((a.project/'src/sly_lane_following/config/e4_pure_pursuit.yaml').read_text()))
    videos=[cv2.VideoCapture(str(out/(n+'_diag_frames.mp4'))) for n in ('v3','night')]
    for filename,indices in [('first_loss.jpg',[628,629,630]),('lane_examples.jpg',[335,465,629,1113])]:
        sheet=[]
        for i in indices:
            v,n=(m[i] for m in models)
            src=cv2.imread(str(out/'frames'/f'{i:04d}_raw.jpg'))
            assert old[i]['stamp_ns']==v['stamp_ns']==n['stamp_ns']
            maps,_=camera_maps(camera,src.shape)
            raw=cv2.remap(src,*maps,cv2.INTER_LINEAR)
            cols=[box(raw,f'OAK RGB    {v["t"]:.3f} s',f'Undistorted for comparison   |   frame {i}')]
            for name,vid,r in zip(('v3','night'),videos,(v,n)):
                img=shot(vid,i)
                cols.append(box(img,name+'   '+r['mode'],f'{r["reason"]}   |   v = {r["speed"]:.3f} m/s'))
            o=old[i]['new']
            cols.append(box(archived(raw,old[i],g,camera),'Archived offline v3   '+str(o.get('observation_mode',o.get('mode'))),
                            o['reason']+'   |   separate replay policy'))
            sheet.append(np.hstack(cols))
        if not cv2.imwrite(str(out/filename),np.vstack(sheet)):raise OSError(filename)
    for v in videos:v.release()

if __name__=='__main__':
    main()
