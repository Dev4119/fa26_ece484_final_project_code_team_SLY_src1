"""Read-only class/size metrics on a completed recorded Highbay trial."""
from bisect import bisect_left
import argparse
import json
from pathlib import Path
from evaluate_m4_road_users import calculate

def read(path):
    with path.open() as stream:
        for ln in stream:yield json.loads(ln)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('out',type=Path);a=p.parse_args()
    begin=json.loads((a.trial/'armed.json').read_text())['sim_stamp']*1e9
    end=json.loads((a.trial/'end.json').read_text())['sim_stamp']*1e9
    observed={r['stamp_ns']:r['objects'] for r in read(a.trial/'media_objects.jsonl') if begin<=r['stamp_ns']<=end}
    stamps=sorted(observed);seen=set();classes={'person':0,'traffic_cone':1};source_frames=0
    def aligned():
        nonlocal source_frames
        for f in read(a.trial/'front_truth.jsonl'):
            t=f['stamp_ns'];w=f['width'];h=f['height']
            if not begin<=t<=end:continue
            source_frames+=1;i=bisect_left(stamps,t);choices=stamps[max(0,i-1):i+1]
            if not choices:continue
            st=min(choices,key=lambda s:abs(t-s))
            if st in seen or abs(st-t)>65e6:continue
            seen.add(st);gt=[]
            for b in f['boxes']:
                if b['class_name'] not in classes:continue
                x,y,X,Y=b['xyxy']
                gt.append(dict(cls=classes[b['class_name']],xyxy=[x,y,X,Y],
                               difficulty='small' if Y-y<24 else 'clipped' if min(x,y)<=1 or X>=w-1 or Y>=h-1 else 'clear'))
            det=[dict(cls=classes[q['class_name']],xyxy=q['xyxy'],score=q['confidence']) for q in observed[st] if q['class_name'] in classes]
            yield dict(source='gazebo',uid=t,height=h,width=w,boxes=gt,predictions=det)
    scores=calculate(aligned(),0)
    out=dict(trial=str(a.trial),source_frames=source_frames,matched_frames=len(seen),size_pixels=24,
             association_max_dt_s=.065,box_iou=.5,metrics=scores['metrics'].get('sim',{}),
             individual_cone_as_person_frames=len(scores['cone_as_person_iou03_images']))
    a.out.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps({k:v.get('clear',{}) for k,v in out['metrics'].items()}))
if __name__=='__main__':main()
