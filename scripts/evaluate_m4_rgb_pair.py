"""Compare frozen RGB branches on labelled frames without modifying the labels."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import cv2
from ultralytics import YOLO
from evaluate_m4_road_users import calculate
from sly_lane_following.stop_yolo import StopYolo, road_user_image, fuse_road_users

def zoom_cones(model, bgr, size, device):
    """Two overlapping full-height crops resolve small cones; keep original pixel coordinates."""
    h, w = bgr.shape[:2]
    span = int(round(.61*w))
    offsets = (0, w-span)
    crops = [bgr[:, x:x+span] for x in offsets]
    predictions = model.predict(crops, imgsz=size, conf=.05, iou=.65,
                                classes=[1], device=device, verbose=False, save=False)
    out=[]
    for offset, data in zip(offsets,predictions):
        for x,y,X,Y,score,_ in data.boxes.data.detach().cpu().tolist():
            if (offset and x<=1) or (offset+span<w and X>=span-1):
                continue
            out.append(dict(class_name='traffic_cone',confidence=score,xyxy=[offset+x,y,offset+X,Y]))
    return out


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset',type=Path);p.add_argument('primary',type=Path);p.add_argument('weights',type=Path)
    p.add_argument('out',type=Path);p.add_argument('--split',required=True,choices=('val','test','extra','train'))
    p.add_argument('--size',type=int,default=768);p.add_argument('--dark-size',type=int,default=640)
    p.add_argument('--thresholds',nargs='+',type=float,default=[.25]);p.add_argument('--fallback',nargs='+',type=float,default=[.55])
    p.add_argument('--zoom-size',type=int,default=0);p.add_argument('--zoom-thresholds',nargs='+',type=float,default=[.4]);
    p.add_argument('--device',default='0');args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    primary=StopYolo(args.primary,args.device);aux=YOLO(str(args.weights))
    records=[r for r in json.loads((args.dataset/'manifest.json').read_text()) if r['split']==args.split]
    for r in records:
        rgb=cv2.imread(r['source_image'])
        if rgb is None:raise FileNotFoundError(r['source_image'])
        processed=road_user_image(rgb)
        pred=aux.predict(processed,imgsz=args.dark_size if processed is not rgb else args.size,conf=.05,iou=.7,classes=[0,1],device=args.device,verbose=False)[0]
        r['raw_road_yolo']=[dict(class_name=aux.names[int(cls)],xyxy=[x,y,X,Y],confidence=float(c)) for x,y,X,Y,c,cls in pred.boxes.data.cpu().tolist()]
        r['raw_coco']=primary.detect(rgb)
        r['raw_zoom']=zoom_cones(aux,processed,args.zoom_size,args.device) if args.zoom_size else []
    rawpath=args.out/f'{args.split}_raw_rgb.jsonl'
    rawpath.write_text(''.join(json.dumps(r)+'\n' for r in records))
    scores={}
    for conf in args.thresholds:
        for fb in args.fallback:
          for zconf in args.zoom_thresholds:
            for r in records:
                merged=fuse_road_users(r['raw_coco'],r['raw_road_yolo']+[v for v in r['raw_zoom'] if v['confidence']>=zconf],conf,fb)
                r['predictions']=[dict(cls=0 if v['class_name']=='person' else 1,score=v['confidence'],xyxy=v['xyxy']) for v in merged]
            key=f'{conf:.2f}_{fb:.2f}' + (f'_zoom{zconf:.2f}' if args.zoom_size else ''); scored=calculate(records,0)
            for source in sorted(set(r['source'] for r in records)):
                group=calculate([r for r in records if r['source']==source],0)
                scored.setdefault('by_source',{})[source]=group['metrics'].get('combined',{})
            scores[key]=scored
            print(key,[(c,m.get('clear',{}).get('precision'),m.get('clear',{}).get('recall')) for c,m in scored['metrics']['combined'].items()],len(scored['cone_as_person_iou03_images']))
    (args.out/f'{args.split}_report.json').write_text(json.dumps(scores,indent=1)+'\n')
if __name__=='__main__':main()
