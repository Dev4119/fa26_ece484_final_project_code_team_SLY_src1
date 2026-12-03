"""Select the cone cutoff on the native validation set and freeze it for native test."""
import argparse,json
from pathlib import Path
from evaluate_m4_road_users import calculate
from sly_lane_following.stop_yolo import fuse_road_users

def score(rows,ct):
    for r in rows:
        aux=[d for d in r['raw_road_yolo'] if d['class_name']!='traffic_cone' or d['confidence']>=ct]
        vals=fuse_road_users(r['raw_coco'],aux,.20,.45)
        r['predictions']=[dict(cls=int(d['class_name']=='traffic_cone'),score=d['confidence'],xyxy=d['xyxy']) for d in vals]
    s=calculate(rows,0)
    s['by_source']={k:calculate([r for r in rows if r['source']==k],0)['metrics']['combined'] for k in sorted(set(r['source'] for r in rows))}
    return s

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('data',type=Path);a=p.parse_args()
    val=list(map(json.loads,(a.data/'val_raw_rgb.jsonl').open()));grid={}
    for i in range(4,17):
        q=round(i*.05,2);grid[q]=score(val,q)
    passing=[]
    for q,s in grid.items():
        if not s['cone_as_person_iou03_images'] and all(min(v['clear']['precision'],v['clear']['recall'])>=.90 for v in s['metrics']['combined'].values()):
            passing.append(q)
    if not passing:
        print('No candidate clears the development gate')
        (a.data/'candidate_selection.json').write_text(json.dumps({'eligible':False,'grid':grid},indent=1)+'\n');return
    cut=min(passing)
    out={'eligible':True,'cone_threshold':cut,'person_threshold':.20,'coco_person_threshold':.45,'selection':'Lowest cutoff passing 90/90 clear for both classes and zero cone-as-person on validation','grid':grid}
    for split in ('test','extra'):
        f=a.data/(split+'_raw_rgb.jsonl')
        if f.exists():out[split]=score(list(map(json.loads,f.open())),cut)
    (a.data/'candidate_selection.json').write_text(json.dumps(out,indent=1)+'\n')
    print('Selected',cut)
    if 'test' in out:
        print({k:v['clear'] for k,v in out['test']['metrics']['combined'].items()})
if __name__=='__main__':main()
