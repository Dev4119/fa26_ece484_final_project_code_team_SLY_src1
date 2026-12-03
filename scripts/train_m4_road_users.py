"""Build and fit the optional person / traffic_cone observer from reviewed RGB labels."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil

import cv2
import numpy as np
import yaml
from sly_lane_following.stop_yolo import road_user_image

CLASSES = {0:"person",1:"traffic_cone"}


def yolo_boxes(boxes,w,h):
    lines=[]
    for b in boxes:
        x,y,X,Y=b['xyxy']
        lines.append(f"{b['cls']} {(x+X)/2/w:.7f} {(y+Y)/2/h:.7f} {(X-x)/w:.7f} {(Y-y)/h:.7f}")
    return '\n'.join(lines)+ ('\n' if lines else '')


def build(args):
    source=args.root/'road_users'
    dataset=args.dataset.resolve()
    dataset.mkdir(parents=True,exist_ok=False)
    records=[]
    for r in json.loads((source/'labels_reviewed.json').read_text()):
        src=source/'raw'/r['source']/f"{r['frame']:04d}_raw.jpg"
        records.append((r,src))
    if args.sim:
        def sim_rows():
            for part in ('train','val','test'):
                base=args.sim/part
                for line in (base/'manifest.jsonl').read_text().splitlines():
                    yield base,json.loads(line)
        for base,sim in sim_rows():
            f=base/sim['file']
            if sha256(f.read_bytes()).hexdigest()!=sim["sha256"]:
                raise ValueError(f"Gazebo image hash mismatch for {f}")
            h,w=cv2.imread(str(f)).shape[:2]
            boxes=[]
            for cls,x,y,X,Y in sim['boxes']:
                if int(cls) not in CLASSES:raise ValueError(f"unexpected simulation class {cls}")
                difficulty="small" if Y-y<24 else ("clipped" if min(x,y)<=1 or X>=w-1 or Y>=h-1 else "clear")
                boxes.append(dict(cls=int(cls),xyxy=[x,y,X,Y],difficulty=difficulty))
            records.append((dict(uid="sim_"+f.stem,source="gazebo",split=sim["split"],
                                group=sim['group'],boxes=boxes),f))
    for split in ('train','val','test'):
        for folder in ('images','labels'):(dataset/folder/split).mkdir(parents=True)
    groups={}
    annotated=[]
    for r,f in records:
        split,uid=r['split'],r['uid']
        if r['group'] in groups and groups[r['group']]!=split:raise ValueError(f"cross-split group {r['group']}")
        groups[r['group']]=split
        target=dataset/'images'/split/(uid+f.suffix)
        h,w=cv2.imread(str(f)).shape[:2]
        original=cv2.imread(str(f))
        processed=road_user_image(original)
        if processed is original:
            shutil.copyfile(f,target)
        else:
            target=target.with_suffix('.png')
            if not cv2.imwrite(str(target),processed):
                raise IOError(target)
        (dataset/'labels'/split/(uid+'.txt')).write_text(yolo_boxes(r['boxes'],w,h))
        annotated.append(dict(r,path=str(target),source_image=str(f.resolve()),width=w,height=h,sha256=sha256(f.read_bytes()).hexdigest()))
    # Check full-image identity across splits before training.
    by_hash={}
    for r in annotated:
        previous=by_hash.setdefault(r['sha256'],r['split'])
        if r['split']!=previous:raise ValueError(f"duplicate across splits: {r['uid']}")
    (dataset/'manifest.json').write_text(json.dumps(annotated,indent=1)+'\n')
    training=[]
    for r in annotated:
        if r['split']=='train':
            training.extend([r['path']]*(2 if r['source']!='gazebo' else 1))
    (dataset/'train.txt').write_text('\n'.join(training)+'\n')
    (dataset/'data.yaml').write_text(yaml.safe_dump(dict(path=str(dataset),train='train.txt',
         val='images/val',test='images/test',names=CLASSES),sort_keys=False))


def train(args):
    from ultralytics import YOLO
    model=YOLO(str(args.weights))
    model.train(data=str((args.dataset/'data.yaml').resolve()),project=str(args.out.resolve()),
        name='fit',exist_ok=False,epochs=args.epochs,batch=8,imgsz=args.size,workers=0,
        seed=484,optimizer='AdamW',lr0=.001, lrf=.05, patience=12, device=args.device,
        amp=False, plots=False, freeze=4, close_mosaic=5, mosaic=.6, degrees=2., translate=.08,
        scale=.35, fliplr=.5, hsv_h=.012, hsv_s=.35, hsv_v=.28, save=True,verbose=False)


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='cmd',required=True)
    a=sub.add_parser('build');a.add_argument('root',type=Path);a.add_argument('dataset',type=Path);a.add_argument('--sim',type=Path)
    a=sub.add_parser('train');a.add_argument('dataset',type=Path);a.add_argument('weights',type=Path);a.add_argument('out',type=Path)
    a.add_argument('--size',type=int,default=640);a.add_argument('--epochs',type=int,default=50);a.add_argument('--device',default='0')
    args=p.parse_args();{'build':build,'train':train}[args.cmd](args)

if __name__=='__main__':main()
