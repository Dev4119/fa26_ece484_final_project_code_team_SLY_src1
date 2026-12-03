"""Fit a cone-focused head to additional manually reviewed native e4 training frames."""
import argparse
import json
from pathlib import Path
import random
import cv2
import numpy as np
import yaml
from sly_lane_following.stop_yolo import road_user_image

# Horizontal locations read from each rendered 640-pixel human review panel.
# Keep the complete mark at each reviewed position, rejecting red tape/vegetation/vehicles.
REVIEW={
234:[354,375,402,436,466],257:[318,339,400,431],279:[283,306,335,371,402],302:[252,276,305,344,377],
322:[232,258,288,330,364],343:[216,242,276,319,356],367:[194,222,258,304,342],401:[167,198,238,288,330],
440:[167,200,243,301,349],491:[213,248,296,364,425],521:[233,270,323,402,476],
552:[235,275,336,429,517],600:[236,282,357,486,607],658:[281,339,454],693:[346,423,603],
727:[460,592],1293:[],1322:[24],1350:[112,173],1400:[158,198,252,323,385],1450:[233,273,337,433,522],
1483:[222,269,343,466,580],1509:[238,290,382,547],1544:[321,391,548]}
MANUAL={257:[[434,252,441,265]],1350:[[24,289,36,308]]}

def build(root,extra):
    base=root/'road_users';out=extra/'head';out.mkdir(exist_ok=False)
    data=out/'data';(data/'images/train').mkdir(parents=True);(data/'labels/train').mkdir(parents=True)
    rng=random.Random(484);reviewed=[];train=[]
    original=json.loads((base/'v2/dataset/manifest.json').read_text())
    for rec in json.loads((extra/'proposals.json').read_text()):
        idx=rec['frame'];boxes=[]
        for cx in REVIEW[idx]:
            candidates=[v for v in rec['boxes'] if abs((v[0]+v[2])/2/1.2-cx)<=8]
            if not candidates:raise ValueError((idx,cx))
            box=list(max(candidates,key=lambda v:v[3]-v[1]))
            boxes.append(box)
        boxes.extend(MANUAL.get(idx,[]));f=extra/f'{idx:04}.png';im=cv2.imread(str(f));h,w=im.shape[:2]
        reviewed.append(dict(frame=idx,stamp_ns=rec['stamp_ns'],split='train',source='oak_front_image',boxes=boxes))
        for aug in range(3):
            rgb=im.copy()
            if aug:
                shade=np.full((h,w),rng.uniform(.055,.16),np.float32)
                yy,xx=np.mgrid[0:h,0:w]
                for cx in (.3,.7):
                    shade+=rng.uniform(.2,.43)*np.exp(-.5*((xx/w-cx)/.22)**2-.5*((yy/h-.66)/.16)**2)
                rgb=np.uint8(np.clip(rgb**1.*shade[...,None],0.,255.))
                # Reflective training texture is retained in the weakly exposed stripe.
                for x,y,X,Y in boxes:
                    patch=im[y:Y,x:X].astype(float);lo=patch.min(axis=2);hi=patch.max(axis=2)
                    refl=np.clip((lo/(hi+1)-.52)*3,0,1)*np.clip((hi-np.percentile(hi,45))/(np.percentile(hi,98)-np.percentile(hi,45)+1),0,1)
                    rgb[y:Y,x:X]=np.clip(rgb[y:Y,x:X].astype(float)+rng.uniform(7,33)*refl[...,None],0,255)
            p=data/'images/train'/f'camera_{idx}_{aug}.png';cv2.imwrite(str(p),road_user_image(rgb))
            (data/'labels/train'/(p.stem+'.txt')).write_text(''.join(f'1 {(x+X)/2/w:.6f} {(y+Y)/2/h:.6f} {(X-x)/w:.6f} {(Y-y)/h:.6f}\n' for x,y,X,Y in boxes))
            train.append(str(p))
    for src,n in [('gazebo',40),('e4_night1',10),('run_20261118_200350',8),('composite',15),('Penn-Fudan',8),('oak_front_image',13)]:
        chosen=[r['path'] for r in original if r['split']=='train' and r['source']==src];rng.shuffle(chosen);train+=chosen[:n]
    (data/'train.txt').write_text('\n'.join(train)+'\n');(extra/'reviewed_boxes.json').write_text(json.dumps(reviewed,indent=1)+'\n')
    (data/'val.txt').write_text('\n'.join(r['path'] for r in original if r['split']=='val')+'\n')
    (data/'data.yaml').write_text(yaml.safe_dump(dict(path=str(data),train='train.txt',val='val.txt',names={0:'person',1:'traffic_cone'})))
    print('Manually reviewed',len(reviewed),'new frames;',sum(len(x['boxes']) for x in reviewed),'real cone boxes')
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('action',choices=('build','fit'));a=p.parse_args();r=a.root.resolve();extra=r/'road_users/extra_cone'
    if a.action=='build':build(r,extra);return
    import torch
    from ultralytics import YOLO
    torch.set_num_threads(2)
    YOLO(str(r/'models/person_cone_v2.pt')).train(data=str(extra/'head/data/data.yaml'),project=str(extra/'head'),name='fit',
       epochs=8,batch=4,imgsz=640,device='cpu',seed=484,optimizer='AdamW',freeze=23,lr0=.00032,
       lrf=.08,warmup_epochs=1,workers=0,patience=6,mosaic=.15,close_mosaic=2,scale=.2,
       translate=.05,hsv_s=.25,hsv_v=.15,amp=False,plots=False,verbose=False)
if __name__=='__main__':main()
