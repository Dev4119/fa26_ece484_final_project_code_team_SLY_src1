"""Render disjoint training/validation/test layouts and visible 2-D instance labels in Gazebo."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from m4_lap_world import BASE, camera, get_world, make_cone, person

# Separate physical spots, outfits/poses and backgrounds are recorded in manifest.
# The same two OSRF people and the same model of cone may appear across splits.
GROUPS = [
 ('train','east_straight',-11,6,.07),('train','west_gate',-52,-21,1.1),
 ('train','south_grass',-11,-24,2.7), ('train','outer_bend',14,-8,-1.4),
 ('val','north_grass',-35,9,-.5), ('val','south_east',2,-25,1.9),
 ('test','west_curve',-54,1,-1.0), ('test','south_west',-33,-23,1.4)]
FOV=1.3962634
W,H=800,600


def create(directory, split):
    tree,world,_=get_world(BASE)
    for idx,(part,group,x,y,yaw) in enumerate(GROUPS):
        if part != split: continue
        def relative(a,b):
            return x+a*math.cos(yaw)-b*math.sin(yaw), y+a*math.sin(yaw)+b*math.cos(yaw)
        pos=relative(0,(-1)**idx*1.35)
        person(world,'person_'+group,('standing','walking')[idx%2],*pos,yaw+(.3,.9,1.4,-.7)[idx%4])
        make_cone(world,'cone_'+group,*relative(1.3*(-1)**idx,-1.1*(-1)**idx),z=.22)
        if idx%2==0: make_cone(world,'cone_further_'+group,*relative(3.8,-.35),z=.22)
    model=camera(world,'m4_survey','/sly/survey/rgb',[-15,0,1.65,0,0,0],width=W,height=H,fov=FOV,fps=8)
    label_model=camera(world,'labels','/sly/survey/boxes',[0]*6,kind='boundingbox_camera',width=W,height=H,fov=FOV,fps=8)
    model.find('link').append(label_model.find('link/sensor'))
    world.remove(label_model)
    tree.write(directory/'survey.sdf',encoding='utf-8',xml_declaration=True)


def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nsec


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dest',type=Path)
    parser.add_argument('--split', required=True, choices=['train','val','test'])
    parser.add_argument('--views',type=int,default=18)
    args=parser.parse_args()
    out=args.dest.resolve()
    out.mkdir(parents=True,exist_ok=False)
    create(out, args.split)
    os.environ['GZ_PARTITION']='sly_training_'+str(os.getpid())
    os.environ['GZ_SIM_RESOURCE_PATH']=str(BASE.parents[1]/'models')
    log=(out/'gazebo.log').open('w')
    gz=subprocess.Popen(['gz','sim','-s','-r','--headless-rendering','-v2',str(out/'survey.sdf')],
                        start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
    bus=Node();cv2.setNumThreads(1)
    frame,boxes={},{}
    lock=threading.Condition()
    def receive(store,key,m):
        with lock:
            store[stamp(m)]=m
            while len(store)>32:store.pop(next(iter(store)))
            lock.notify_all()
    bus.subscribe(Image,'/sly/survey/rgb',lambda m:receive(frame,'rgb',m))
    bus.subscribe(AnnotatedAxisAligned2DBox_V,'/sly/survey/boxes',lambda m:receive(boxes,'labels',m))
    def get_pair(after,timeout):
        end=time.monotonic()+timeout
        with lock:
            while True:
                common=sorted(s for s in frame.keys() & boxes.keys() if s>=after)
                if common:
                    s=common[0]
                    return s,frame[s],boxes[s]
                if gz.poll() is not None or time.monotonic()>end:
                    raise RuntimeError(f'No paired native RGB and visible_2d boxes; received {len(frame)} RGB and {len(boxes)} box messages')
                lock.wait(.15)
    try:
        get_pair(0,55)
        with (out/'manifest.jsonl').open('w',buffering=1) as manifest:
            for idx,(part,group,x,y,yaw) in enumerate(GROUPS):
                if part != args.split: continue
                for typ in ('images','labels'):(out/typ/part).mkdir(parents=True,exist_ok=True)
                for ix in range(args.views):
                    rng=np.random.default_rng(48410*idx+ix)
                    distance=(3.5,5.5,8.,12.,17.,22.)[ix%6]+rng.uniform(-.4,.4)
                    yawcam=yaw+rng.uniform(-.24,.24)
                    lat=rng.uniform(-2.,2.)
                    camx=x-math.cos(yawcam)*distance-math.sin(yawcam)*lat
                    camy=y-math.sin(yawcam)*distance+math.cos(yawcam)*lat
                    camz=rng.uniform(1.35,1.95)
                    aim=math.atan2(y-camy,x-camx)+rng.uniform(-.13,.13)
                    pitch=rng.uniform(-.025,.115)
                    p=Pose();p.name='m4_survey'
                    p.position.x,p.position.y,p.position.z=camx,camy,camz
                    ca,sa,cp,sp=math.cos(aim/2),math.sin(aim/2),math.cos(pitch/2),math.sin(pitch/2)
                    p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z=ca*cp,-sa*sp,ca*sp,sa*cp
                    ok,res=bus.request('/world/highbay_testbed/set_pose',p,Pose,Boolean,2000)
                    if not ok or not res.data:raise RuntimeError('Camera pose request failed')
                    with lock:after=max(frame,default=0)+375_000_000
                    s,im,truth=get_pair(after,8)
                    rgb=np.frombuffer(im.data,np.uint8).reshape(im.height,im.step)[:,:3*im.width].reshape(im.height,im.width,3)
                    if im.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type.values_by_number[im.pixel_format_type].name!="RGB_INT8":raise ValueError(f'Unexpected image format {im.pixel_format_type}')
                    det=[]
                    for b in truth.annotated_box:
                        if b.label not in (10,20): continue
                        x1,y1=np.clip([b.box.min_corner.x,b.box.min_corner.y],[0,0],[W,H])
                        x2,y2=np.clip([b.box.max_corner.x+1,b.box.max_corner.y+1],[0,0],[W,H])
                        if x2>x1 and y2>y1:det.append((0 if b.label==10 else 1,x1,y1,x2,y2))
                    stem=f'{group}_{ix:02d}'
                    jpg=out/'images'/part/(stem+'.jpg')
                    cv2.imwrite(str(jpg),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),[cv2.IMWRITE_JPEG_QUALITY,94])
                    (out/'labels'/part/(stem+'.txt')).write_text(''.join(
                        f'{cls} {(x1+x2)/2/W:.8f} {(y1+y2)/2/H:.8f} {(x2-x1)/W:.8f} {(y2-y1)/H:.8f}\n'
                        for cls,x1,y1,x2,y2 in det))
                    manifest.write(json.dumps(dict(file=str(jpg.relative_to(out)),split=part,group=group,
                        camera_xyz_rpy=[camx,camy,camz,0,pitch,aim],stamp_ns=s,boxes=det,
                        source='Gazebo native camera plus same-time colocated visible_2d instance raster',
                        sha256=hashlib.sha256(jpg.read_bytes()).hexdigest()))+'\n')
                print('Rendered',part,group,args.views,'frames',flush=True)
    finally:
        if gz.poll() is None:os.killpg(gz.pid,signal.SIGINT)
        try:gz.wait(timeout=6)
        except subprocess.TimeoutExpired:os.killpg(gz.pid,signal.SIGTERM)
        log.close()


if __name__=='__main__':
    main()

