"""Cache original-image, source-stamped RGB detector evidence for a bounded causal tracking experiment."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import cv2
import numpy as np
from m4_detect_bag import images
from sly_lane_following.stop_yolo import RoadUserYolo

BAGS=['oak_front_image','run_20261118_200350','run_20261118_200841']


def frame_id(row):
    return int(row['uid'].rsplit('_',1)[1])


def prepare(root, bags, out, split):
    manifests={'train':root/'road_users/v2/dedup_native/manifest.json','val':root/'road_users/v2/native_dataset/manifest.json','test':root/'road_users/v2/native_dataset/manifest.json'}
    sources={'e4_day':BAGS[0], 'e4_night1':BAGS[1], **{b:b for b in BAGS}}
    labels=[row for row in json.loads(manifests[split].read_text()) if row['split']==split and row['source'] in sources]
    if split=='train':
        for row in json.loads((root/'road_users/extra_cone/reviewed_boxes.json').read_text()):
            boxes=[dict(cls=1,xyxy=b,difficulty=('clipped' if min(b[0],b[1],768-b[2],480-b[3])<=1 else 'small' if b[3]-b[1]<24 else 'clear')) for b in row['boxes']]
            labels.append(dict(uid=f"far_{row['frame']}",source=BAGS[0],split='train',boxes=boxes,width=768,height=480))
    out.mkdir(parents=True,exist_ok=True)
    (out/'labels.json').write_text(json.dumps(labels,indent=1)+'\n')
    detector=RoadUserYolo(root/'models/yolo11n.pt',root/'models/person_cone_v2.pt','cpu')
    for name in BAGS:
        anchors={frame_id(row) for row in labels if sources[row['source']]==name}
        work={j for i in anchors for j in range(max(0,i-10),i+1)}
        if split=='test' and name==BAGS[2]:
            work.update(range(1370,1501))
        if not work:continue
        bag=bags/name if name==BAGS[0] else bags/'results1118/e4'/name
        folder=out/name;folder.mkdir(exist_ok=True)
        with (folder/'frames.jsonl').open('w') as stream:
            for i,stamp,t,image in images(bag,work,None if name==BAGS[0] else {}):
                objects,raw=detector.detect_with_candidates(image)
                gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
                cv2.imwrite(str(folder/f'{i:04d}.png'),gray)
                r=dict(frame=i,stamp_ns=stamp,t_s=t,rgb_sha256=sha256(image.tobytes()).hexdigest(),objects=objects,raw_candidates=raw)
                stream.write(json.dumps(r)+'\n')
        print(split,name,len(work),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('bags',type=Path);p.add_argument('out',type=Path);p.add_argument('split',choices=['train','val','test'])
    a=p.parse_args();prepare(a.root,a.bags,a.out/a.split,a.split)
