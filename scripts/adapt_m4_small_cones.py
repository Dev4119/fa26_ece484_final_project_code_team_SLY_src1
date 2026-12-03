"""Offline small-object experiment. Reuse camera textures and train the detection head only."""
import argparse
import json
import random
from pathlib import Path
import cv2
import numpy as np
import yaml
from sly_lane_following.stop_yolo import road_user_image

def labels_line(c,b,w,h):
    x,y,X,Y=b
    return f'{c} {(x+X)/2/w:.7f} {(y+Y)/2/h:.7f} {(X-x)/w:.7f} {(Y-y)/h:.7f}'

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('action',choices=('build','fit'))
    p.add_argument('--device',default='cpu');p.add_argument('--epochs',type=int,default=9);args=p.parse_args()
    r=args.root.resolve();v=r/'road_users/v2';o=r/'road_users/cone_head';data=o/'data'
    if args.action=='fit':
        import torch
        from ultralytics import YOLO
        torch.set_num_threads(2);net=YOLO(str(r/'models/person_cone_v2.pt'))
        net.train(data=str(data/'data.yaml'),project=str(o),name='fit',epochs=args.epochs,batch=4,imgsz=640,workers=0,
            device=args.device,seed=484,freeze=23,amp=False,optimizer='AdamW',lr0=.00045,lrf=.05,
            warmup_epochs=1,patience=6,mosaic=.2,close_mosaic=2,scale=.20,translate=.05,
            hsv_s=.25,hsv_v=.12,plots=False,verbose=False)
        return
    if data.exists():raise FileExistsError(data)
    (data/'images/train').mkdir(parents=True);(data/'labels/train').mkdir(parents=True)
    all_records=json.loads((v/'dataset/manifest.json').read_text());train=[a for a in all_records if a['split']=='train']
    rng=random.Random(118);roads=[a for a in train if a['source'] in ('oak_front_image','e4_day')]
    nights=[a for a in train if a['source'] in ('e4_night1','run_20261118_200350')]
    bgs=roads+nights
    patches=[]
    for a in roads:
       im=cv2.imread(a['source_image'])
       for g in a['boxes']:
        if g['cls']!=1:continue
        x,y,X,Y=map(int,g['xyxy']);crop=im[y:Y,x:X]
        if crop.shape[0]<18 or crop.shape[1]<5:continue
        h,w=crop.shape[:2];mask=np.zeros((h,w),np.uint8)
        hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)
        red=np.uint8(((hsv[:,:,0]<13)|(hsv[:,:,0]>163))&(hsv[:,:,1]>58))*255
        ys,xs=np.where(red)
        if len(ys)>8:
            pts=np.stack([xs,ys],axis=1).astype(np.int32)
            tip=pts[pts[:,1]<=np.percentile(ys,30),0];xt=np.median(tip)/w if len(tip) else .5
        else:xt=.5
        polygon=np.array([[xt-.08,.01],[xt+.06,.01],[.82,.76],[.98,.84],[.99,.96],[.01,.98],[.01,.85],[.16,.78]])
        cv2.fillConvexPoly(mask,np.int32(polygon*[w-1,h-1]),255)
        patches.append((crop,mask,a['uid']))
    trainlist=[];audit=[]
    for i in range(72):
        dark=i%4!=0
        bg=rng.choice(nights if dark else roads);im=cv2.imread(bg['source_image']);h,w=im.shape[:2]
        labs=[(x['cls'],x['xyxy']) for x in bg['boxes']];sources=[]
        for col in range(4):
          crop,mask,uid=rng.choice(patches);H=rng.randint(15,62);W=max(5,round(crop.shape[1]*H/crop.shape[0]))
          x=rng.randint(int(w*.235*col)+8,min(w-W,int(w*(.18+.235*col))))
          y=int(h*.52+H*.35+rng.randint(-10,22));X,Y=x+W,y+H
          if any(max(0,min(X,b[2])-max(x,b[0]))*max(0,min(Y,b[3])-max(y,b[1]))>.18*W*H for _,b in labs):continue
          chip=cv2.resize(crop,(W,H),interpolation=cv2.INTER_LINEAR).astype(float)
          alpha=cv2.resize(mask,(W,H)).astype(float)[...,None]/255.
          if dark:
            # The daylight cone's own white stripes respond more strongly to the headlight than the orange paint.
            hi=chip.max(axis=2);lo=chip.min(axis=2)
            stripe=np.clip((lo/(hi+1)-.50)/.38,0,1)*np.clip((hi-np.percentile(hi,46))/(np.percentile(hi,95)-np.percentile(hi,46)+1),0,1)
            chip=chip*rng.uniform(.07,.36)+stripe[...,None]*rng.uniform(35,170)
          else: chip*=rng.uniform(.45,1.05)
          if i%3==0 and H>28:alpha[:H//3,:min(W//3,5)]=0
          im[y:Y,x:X]=np.clip(im[y:Y,x:X]*(1-alpha)+chip*alpha,0,255).astype('uint8')
          labs.append((1,[x,y,X,Y]));sources.append(uid)
        dest=data/'images/train'/f'stripes_{i:03}.png';cv2.imwrite(str(dest),road_user_image(im))
        (data/'labels/train'/(dest.stem+'.txt')).write_text(''.join(labels_line(c,b,w,h)+'\n' for c,b in labs))
        trainlist.append(str(dest));audit.append(dict(sample=dest.name,background=bg['uid'],cone_sources=sources))
    for source,n in [('gazebo',34),('e4_day',10),('e4_night1',8),('oak_front_image',16),('composite',10),('Penn-Fudan',6)]:
        subset=[a['path'] for a in train if a['source']==source];rng.shuffle(subset);trainlist.extend(subset[:n])
    (data/'train.txt').write_text('\n'.join(trainlist)+'\n')
    (data/'dev.txt').write_text('\n'.join(a['path'] for a in all_records if a['split']=='val')+'\n')
    (data/'data.yaml').write_text(yaml.safe_dump({'path':str(data),'train':'train.txt','val':'dev.txt','names':{0:'person',1:'traffic_cone'}}))
    (data/'provenance.json').write_text(json.dumps(audit,indent=1)+'\n')
if __name__=='__main__':main()
