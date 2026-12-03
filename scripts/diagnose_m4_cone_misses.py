"""Classify false negatives on immutable road-user target labels, using pre-threshold boxes."""
import argparse
from collections import Counter
import json
from pathlib import Path
from sly_lane_following.stop_yolo import fuse_road_users, box_overlap

def nearby(a,b):
 x,y,X,Y=a;cx=(b[0]+b[2])*.5;cy=(b[1]+b[3])*.5
 return x-.25*(X-x)<=cx<=X+.25*(X-x) and y-.25*(Y-y)<=cy<=Y+.25*(Y-y)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('raw',type=Path);p.add_argument('out',type=Path)
 p.add_argument('--cone-threshold',type=float,default=.2);a=p.parse_args()
 records=[];counts=Counter()
 for r in map(json.loads,a.raw.open()):
  if r['source']=='gazebo':continue
  proposals=[d for d in r['raw_road_yolo'] if d['class_name']=='traffic_cone']
  filtered=[d for d in r['raw_road_yolo'] if d['class_name']!='traffic_cone' or d['confidence']>=a.cone_threshold]
  accepted=sorted([d for d in fuse_road_users(r['raw_coco'],filtered,.20,.45) if d['class_name']=='traffic_cone'],key=lambda v:-v['confidence'])
  reference=[g for g in r['boxes'] if g['cls']==1];used=set()
  for d in accepted:
   match=max(((box_overlap(d['xyxy'],g['xyxy']),i) for i,g in enumerate(reference) if i not in used),default=(0,None))
   if match[0]>=.5:used.add(match[1])
  for n,g in enumerate(reference):
   size=g['difficulty'];counts[r['source'],size,'gt']+=1
   if n in used:counts[r['source'],size,'matched']+=1;continue
   near=[(box_overlap(g['xyxy'],d['xyxy']),d['confidence'],d['xyxy']) for d in proposals if nearby(g['xyxy'],d['xyxy']) and box_overlap(g['xyxy'],d['xyxy'])>=.10]
   hi=max(near,default=(0.,None,None));cat=(
    'threshold' if any(i>=.5 and sc<a.cone_threshold for i,sc,_ in near) else
    'suppression_or_competing_match' if any(i>=.5 and sc>=a.cone_threshold for i,sc,_ in near) else
    'localization_iou_below_0.5' if near else 'no_local_cone_candidate_at_0.05')
   counts[r['source'],size,cat]+=1;records.append(dict(uid=r['uid'],source=r['source'],size=size,gt=g['xyxy'],reason=cat,best_local=hi))
 a.out.write_text(json.dumps(dict(association='candidate conf>=.05, center in 1.5x GT and IoU>=.10; recognition match IoU>=.50',counts={'/'.join(k):v for k,v in sorted(counts.items())},misses=records),indent=2)+'\n')
 print(dict(counts))
if __name__=='__main__':main()
