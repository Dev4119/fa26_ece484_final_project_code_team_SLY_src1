"""Offline causal cone gap recovery. Only original high-confidence detections seed history."""
import argparse
from collections import deque
from copy import deepcopy
import json
from pathlib import Path
import cv2
import numpy as np
from evaluate_m4_road_users import calculate, overlap
from sly_lane_following.stop_yolo import fuse_road_users

BAGS=['oak_front_image','run_20261118_200350','run_20261118_200841']
SOURCES={'e4_day':BAGS[0],'e4_night1':BAGS[1],**{b:b for b in BAGS}}
MAX_AGE_NS=250_000_000
STRONG_SCORE=.35


def pixel_box(box,w,h):
    x,y,X,Y=np.rint(box).astype(int)
    return max(x,0),max(y,0),min(X,w),min(Y,h)


def local_peak(template,image,center,radius):
    th,tw=template.shape
    h,w=image.shape
    x=max(0,int(center[0]-tw/2-radius));y=max(0,int(center[1]-th/2-radius))
    X=min(w,int(center[0]+tw/2+radius+1));Y=min(h,int(center[1]+th/2+radius+1))
    if Y-y<th or X-x<tw or np.std(template)<3.5:return None
    scores=cv2.matchTemplate(image[y:Y,x:X],template,cv2.TM_CCOEFF_NORMED)
    _,best,_,(u,v)=cv2.minMaxLoc(scores)
    masked=scores.copy()
    # Nearby subpixel variations are one peak. A second plausible location is ambiguous.
    du=max(2,round(.45*tw));dv=max(2,round(.40*th))
    masked[max(0,v-dv):v+dv+1,max(0,u-du):u+du+1]=-1
    return (x+u,y+v,x+u+tw,y+v+th),float(best),float(best-masked.max())


def apparent_box(previous,current,seed,projected_center):
    h,w=current.shape
    x,y,X,Y=pixel_box(seed,w,h)
    if X-x<5 or Y-y<9 or Y-y>135 or min(x,y,w-X,h-Y)<2:return None
    original=previous[y:Y,x:X]
    radius=max(5,min(25,round(.38*(Y-y))))
    search=local_peak(original,current,projected_center,radius)
    if search is None:return None
    box,score,margin=search
    xx,yy,XX,YY=box
    check=local_peak(current[yy:YY,xx:XX],previous,((x+X)/2,(y+Y)/2),radius)
    if check is None:return None
    back,backscore,_=check
    fb_error=float(np.hypot(back[0]-x,back[1]-y))
    if fb_error>max(1.5,.10*(X-x)):return None
    return list(box),min(score,backscore),margin,fb_error


def center(box):
    return (np.array(box[:2])+np.array(box[2:]))*.5


def supported(gray,current,raw,history,stamp):
    cones=[v for v in current if v['class_name']=='traffic_cone']
    people=[v for v in current if v['class_name']=='person']
    weak=[v for v in raw if v.get('source')=='road_users_yolo11n' and v['class_name']=='traffic_cone' and .05<=v['confidence']<.20]
    added=[]
    past=list(history)
    for k,(tlast,prev,seeds) in enumerate(reversed(past)):
        for seed in seeds:
            b=seed['xyxy']
            if any(overlap(b,j['xyxy'])>=.32 for j in cones+added):
                continue
            reference=None
            for tother,_,old in reversed(past[:len(past)-k-1]):
                options=sorted([(overlap(b,z['xyxy']),j,z) for j,z in enumerate(old)],reverse=True)
                if options and options[0][0]>=.50 and (len(options)==1 or options[0][0]-options[1][0]>.15):
                    reference=(tother,options[0][2]['xyxy']);break
            if reference is None:continue
            earlier,previous_box=reference
            drift=(center(b)-center(previous_box))*min(2.,(stamp-tlast)/max(1,tlast-earlier))
            match=apparent_box(prev,gray,b,center(b)+drift)
            if match is None:continue
            box,ncc,margin,fb_error=match
            candidate=max((overlap(box,z['xyxy']),i) for i,z in enumerate(weak)) if weak else (0,None)
            corroborated=candidate[0]>=.50
            if ncc<(.78 if corroborated else .90) or margin<(.05 if corroborated else .10):continue
            if any(overlap(box,z['xyxy'])>=.24 for z in people):continue
            if any(overlap(box,z['xyxy'])>=.26 for z in cones+added):continue
            # An unconfirmed low-score box never becomes new history.
            added.append(dict(class_name='traffic_cone',xyxy=box,confidence=min(.19,seed['confidence']),
                              recovery='weak_candidate_and_template' if corroborated else 'bidirectional_template',
                              source_age_ms=(stamp-tlast)*1e-6,seed_stamp_ns=tlast,prior_stamp_ns=earlier,
                              ncc=ncc,second_peak_margin=margin,forward_backward_error_px=fb_error))
    return added


def predictions(objects):
    return [dict(cls=int(o['class_name']=='traffic_cone'),score=o['confidence'],xyxy=o['xyxy']) for o in objects if o['class_name'] in ('person','traffic_cone')]


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('data',type=Path);p.add_argument('split',choices=['train','val','test']);p.add_argument('--hide-anchor',action='store_true')
    a=p.parse_args();root=a.data.parent.parent
    if a.hide_anchor and a.split=='test':raise ValueError('Synthetic gaps are a development check only')
    folder=a.data/a.split
    labels=json.loads((folder/'labels.json').read_text())
    score_records=[[],[]];ts_rows=[];stable=[];changes=[]
    for bag in BAGS:
        source=folder/bag
        if not (source/'frames.jsonl').exists():continue
        by_idx={}
        for r in labels:
            if SOURCES[r['source']]==bag:by_idx.setdefault(int(r['uid'].rsplit('_',1)[1]),[]).append(r)
        hist=deque();prev=None
        for frame in map(json.loads,(source/'frames.jsonl').open()):
            idx=frame['frame'];stamp=frame['stamp_ns']
            if prev is not None and idx!=prev+1:hist.clear()
            prev=idx
            while hist and stamp-hist[0][0]>MAX_AGE_NS:hist.popleft()
            gray=cv2.imread(str(source/f'{idx:04d}.png'),cv2.IMREAD_GRAYSCALE)
            detections=frame['objects'];raw=frame['raw_candidates']
            hide=a.hide_anchor and idx in by_idx
            if hide:
                detections=[o for o in detections if o['class_name']!='traffic_cone']
                raw=[o for o in raw if o['class_name']!='traffic_cone']
            recovered=supported(gray,detections,raw,hist,stamp)
            for o in recovered:
                changes.append(dict(bag=bag,frame=idx,stamp_ns=stamp,**o))
            for r in by_idx.get(idx,[]):
                for output,obj in zip(score_records,[detections,detections+recovered]):
                    output.append(dict(r,predictions=predictions(obj)))
            if a.split=='test' and bag==BAGS[2] and 1380<=idx<=1500:
                lo=1380 if idx<1440 else 1440;frac=(idx-lo)/60
                gt=[dict(cls=f['cls'],xyxy=(np.array(f['xyxy'])*(1-frac)+np.array(l['xyxy'])*frac).tolist()) for f,l in zip(by_idx[lo][0]['boxes'],by_idx[lo+60][0]['boxes'],strict=True)]
                stable.append(dict(frame=idx,base=identity(gt,detections),temporal=identity(gt,detections+recovered)))
            observed_seeds=[o for o in detections if o['class_name']=='traffic_cone' and o['confidence']>=STRONG_SCORE]
            hist.append((stamp,gray,observed_seeds))
    # Standalone simulation camera views have no sequential history.
    if a.split in ('val','test'):
        src=root/'road_users/v2/native_evaluation'/f'{a.split}_raw_rgb.jsonl'
        for row in map(json.loads,src.open()):
            if row['source']=='gazebo':
                orig=fuse_road_users(row['raw_coco'],row['raw_road_yolo'],.20,.45)
                for output in score_records:output.append(dict(row,predictions=predictions(orig)))
    out=a.data/('synthetic_'+a.split if a.hide_anchor else a.split+'_scores')
    out.mkdir(exist_ok=True)
    result={'split':a.split,'images':len(score_records[0]),'concealed_entire_cone_detector_at_labeled_anchor':a.hide_anchor,'max_history_s':MAX_AGE_NS*1e-9,'strong_confidence':STRONG_SCORE}
    for name,rows in zip(('native','temporal'),score_records):
        result[name]=calculate(rows,0)
    if stable:
        for name in ('base','temporal'):
            cols=np.array([v[name] for v in stable])
            result[name+'_121']={'images':len(stable),'association_iou':.30,'miss_or_wrong_frames':cols.sum(axis=0).tolist(),'longest_consecutive_frames':[streak(x) for x in cols.T],'columns':['person_missed','left_cone_missed','right_cone_missed','cone_as_person']}
        (out/'stability.json').write_text(json.dumps(stable,indent=1)+'\n')
    (out/'recovered.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in changes))
    (out/'summary.json').write_text(json.dumps(result,indent=1)+'\n')
    print(a.split,'hide',a.hide_anchor,'images',result['images'],'added frames/boxes',len({(x['bag'],x['frame']) for x in changes}),len(changes))
    for name in ('native','temporal'):
        print(name,{k:{scope:v.get(scope) for scope in ('clear','all')} for k,v in result[name]['metrics']['combined'].items()})
    if stable:print(result['base_121'],result['temporal_121'])


def identity(gt,objects):
    hits=[[d['class_name'] for d in objects if overlap(g['xyxy'],d['xyxy'])>=.30] for g in gt]
    return [int('person' not in hits[0]),int('traffic_cone' not in hits[1]),int('traffic_cone' not in hits[2]),int(any('person' in h for h in hits[1:]))]


def streak(values):
    best=run=0
    for value in values:
        run=run+1 if value else 0
        best=max(best,run)
    return best
if __name__=='__main__':main()
