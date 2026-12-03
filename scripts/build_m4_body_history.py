"""Read short source-time windows for testing human box continuity, with no ROS control."""
import argparse
from pathlib import Path
import json
import cv2
from m4_detect_bag import images
from sly_lane_following.stop_yolo import StopYolo,road_user_image
from ultralytics import YOLO
BAGS=('oak_front_image','run_20261118_200350','run_20261118_200841')
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('r',type=Path);p.add_argument('bags',type=Path);p.add_argument('split',choices=('dev','test'));a=p.parse_args()
    h=a.r/'road_users/cone_head';d=h/'people_development';out=d/'body_history'/a.split;out.mkdir(parents=True,exist_ok=True)
    data=h/'native_evaluation'; paths=[data/'val_raw_rgb.jsonl',d/'pred/val_raw_rgb.jsonl'] if a.split=='dev' else [data/'test_raw_rgb.jsonl']
    rows=[r for f in paths for r in map(json.loads,f.open()) if r['source'] in BAGS];(out/'labels.json').write_text(json.dumps(rows)+'\n')
    stop=StopYolo(a.r/'models/yolo11n.pt','cpu');net=YOLO(str(h/'fit/weights/best.pt'))
    for bag in BAGS:
        anchors={int(r['uid'].rsplit('_',1)[-1]) for r in rows if r['source']==bag}
        if not anchors:continue
        ids={f for i in anchors for f in range(max(0,i-8),i+1)}
        if a.split=='test' and bag==BAGS[2]:ids.update(range(1372,1501))
        inp=a.bags/bag if bag==BAGS[0] else a.bags/'results1118/e4'/bag
        outbag=out/bag;outbag.mkdir(exist_ok=True)
        with (outbag/'observations.jsonl').open('w') as outstream:
            for i,t,_,im in images(inp,ids,None if bag==BAGS[0] else {}):
                rgb=road_user_image(im);o=net.predict(rgb,imgsz=640 if rgb is not im else 768,conf=.05,iou=.7,classes=[0,1],device='cpu',verbose=False,save=False)[0]
                aux=[dict(class_name=net.names[int(c)],xyxy=[x,y,X,Y],confidence=float(q)) for x,y,X,Y,q,c in o.boxes.data.cpu().tolist()]
                gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);cv2.imwrite(str(outbag/f'{i:04}.png'),gray)
                outstream.write(json.dumps(dict(frame=i,stamp_ns=t,raw_coco=stop.detect(im),raw_road_yolo=aux))+'\n')
        print(bag,len(ids),flush=True)
if __name__=='__main__':main()
