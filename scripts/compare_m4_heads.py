"""Select a single-forward checkpoint interpolation using only train/dev frames."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import torch
from evaluate_m4_road_users import calculate
from sly_lane_following.stop_yolo import fuse_road_users

def metrics(rows,cone_cut):
    for r in rows:
        eligible=[d for d in r['raw_road_yolo'] if d['class_name']!='traffic_cone' or d['confidence']>=cone_cut]
        merged=fuse_road_users(r['raw_coco'],eligible,.20,.45)
        r['predictions']=[dict(cls=int(d['class_name']=='traffic_cone'),score=d['confidence'],xyxy=d['xyxy']) for d in merged]
    return calculate(rows,0)

def f1(q):
    p,r=q['precision'],q['recall']
    return 2*p*r/(p+r) if p and r else 0.

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);args=p.parse_args()
    r=args.root.resolve();v=r/'road_users/v2';c=r/'road_users/cone_head';out=c/'interpolations';out.mkdir(exist_ok=True)
    left=torch.load(r/'models/person_cone_v2.pt',map_location='cpu',weights_only=False)
    right=torch.load(c/'fit/weights/best.pt',map_location='cpu',weights_only=False)
    original=left['model'].state_dict();updated=right['model'].state_dict()
    opts=[]
    def run(data,weights,place,split):
        subprocess.run([sys.executable,'scripts/evaluate_m4_rgb_pair.py',str(data),str(r/'models/yolo11n.pt'),str(weights),
            str(place),'--split',split,'--thresholds','.2','--fallback','.45','--device','cpu'],check=True)
        return list(map(json.loads,(place/(split+'_raw_rgb.jsonl')).read_text().splitlines()))
    for a in (.25,.5,.75):
        d=out/f'weight_{a:.2f}';d.mkdir(exist_ok=True);model=deepcopy(left);state={}
        for k,t in original.items():
            u=updated[k]
            state[k]=torch.lerp(t.float(),u.float(),a).to(t.dtype) if t.is_floating_point() else t.clone()
        model['model'].load_state_dict(state);wts=d/'weights.pt';torch.save(model,wts)
        vr=run(v/'dataset',wts,d,'val')
        for k in (.2,.25,.3,.35,.4,.45,.5,.55,.6,.65):
            grade=metrics(vr,k);m=grade['metrics']['combined']
            if grade['cone_as_person_iou03_images'] or any(min(s['clear']['precision'],s['clear']['recall'])<.9 for s in m.values()):continue
            score=(f1(m['traffic_cone']['clear'])+f1(m['person']['clear'])+f1(m['traffic_cone']['all']))/3
            opts.append(dict(alpha=a,threshold=k,score=score,validation=grade))
    (out/'dev_grid.json').write_text(json.dumps(opts,indent=1)+'\n')
    if not opts:print('No interpolated candidate passed the existing development gate');return
    select=max(opts,key=lambda p:(p['score'],-p['alpha']))
    d=out/f"weight_{select['alpha']:.2f}";wts=d/'weights.pt';scored={}
    for data,split in [('dataset','test'),('native_dataset','test'),('dataset','extra')]:
        records=run(v/data,wts,d/(data+'_'+split),split)
        score=metrics(records,select['threshold'])
        scored[data+'_'+split]={'all':score,'by_source':{src:metrics([rr for rr in records if rr['source']==src],select['threshold']) for src in sorted(set(rr['source'] for rr in records))}}
    (out/'selected.json').write_text(json.dumps(dict(selected=select,weights=str(wts),scores=scored),indent=1)+'\n')
    print(select['alpha'],select['threshold'],scored['dataset_test']['all']['metrics']['combined'])
if __name__=='__main__':main()
