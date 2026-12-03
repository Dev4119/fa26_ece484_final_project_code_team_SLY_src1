"""Run the deployed dual RGB observer on original e4 bag frames, preserving candidates."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from m4_detect_bag import images
from evaluate_m4_road_users import overlap
from sly_lane_following.stop_yolo import RoadUserYolo, road_user_image


def longest(rows, key):
    run = 0
    longest_run = 0
    for row in rows:
        run = run + 1 if row[key] else 0
        longest_run = max(run,longest_run)
    return longest_run


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('results', type=Path)
    p.add_argument('data', type=Path)
    p.add_argument('--device',default='0')
    p.add_argument('--weights',default='person_cone_best.pt')
    p.add_argument('--out',type=Path)
    p.add_argument('--compare-single-frame',action='store_true')
    args=p.parse_args()
    root=args.results
    out=args.out or root/'road_users/sequence'
    out.mkdir(parents=True,exist_ok=True)
    model=RoadUserYolo(root/'models/yolo11n.pt',root/'models'/args.weights,args.device)
    label_rows=json.loads((root/'road_users/labels_reviewed.json').read_text())
    scores={}
    for bagname,source,ranges in [
        ('oak_front_image',args.data/'oak_front_image',[(0,160),(420,700),(1952,2079),(2448,2543)]),
        ('run_20261118_200350',args.data/'results1118/e4/run_20261118_200350',[(0,79),(418,547),(2930,3024)]),
        ('run_20261118_200841',args.data/'results1118/e4/run_20261118_200841',[(1260,1739)])]:
        indices={idx for lo,hi in ranges for idx in range(lo,hi+1)}
        refs={r['frame']:r for r in (json.loads(line) for line in (root/'real'/bagname/'detections.jsonl').open()) if r['frame'] in indices}
        marks={r['frame']:r['boxes'] for r in label_rows if r['source']==bagname}
        stable=[]
        single_disagreements=[]
        agreement={'matching_count_images':0,'max_matched_box_delta_px':0.,'max_matched_confidence_delta':0.,
                   'frames':0,'baseline_stop_boxes':0,'deployed_stop_boxes':0,'count_mismatch_frames':[]}
        output=out/(bagname+'.jsonl')
        with output.open('w') as stream:
            for idx,ts,sec,bgr in images(source,indices,{} if bagname.startswith('run_') else None):
                objects,raw=model.detect_with_candidates(bgr)
                reference=refs.get(idx)
                if reference is None or reference['stamp_ns']!=ts:raise RuntimeError(f'Archived source timestamp mismatch at {idx}')
                prev=sorted((d for d in reference['detections'] if d['class_name']=='stop sign'),key=lambda d:d['xyxy'])
                stops=sorted((d for d in objects if d['class_name']=='stop sign'),key=lambda d:d['xyxy'])
                if args.compare_single_frame:
                    only=sorted((d for d in model.stop.detect(bgr) if d['class_name']=='stop sign'),key=lambda d:d['xyxy'])
                    if only != stops:single_disagreements.append(idx)
                agreement['frames']+=1;agreement['baseline_stop_boxes']+=len(prev);agreement['deployed_stop_boxes']+=len(stops)
                if len(stops)==len(prev):
                    agreement['matching_count_images']+=1
                    for x,y in zip(stops,prev):
                        agreement['max_matched_box_delta_px']=max(agreement['max_matched_box_delta_px'],max(abs(i-j) for i,j in zip(x['xyxy'],y['xyxy'])))
                        agreement['max_matched_confidence_delta']=max(agreement['max_matched_confidence_delta'],abs(x['confidence']-y['confidence']))
                else:
                    agreement['count_mismatch_frames'].append(idx)
                rec={'frame':idx,'stamp_ns':ts,'t_s':sec,'objects':objects,'raw_candidates':raw}
                if bagname=='run_20261118_200841' and 1380<=idx<=1500:
                    # Same two physical cones and same person at all three manually checked anchors.
                    lo=1380 if idx<1440 else 1440
                    a=(idx-lo)/60.
                    matched=[]
                    for first,last in zip(marks[lo],marks[lo+60],strict=True):
                        if first['cls']!=last['cls']:raise ValueError('Anchor identities differ')
                        box=(np.array(first['xyxy'])*(1.-a)+np.array(last['xyxy'])*a).tolist()
                        correct='person' if first['cls']==0 else 'traffic_cone'
                        hits=[d['class_name'] for d in objects if overlap(d['xyxy'],box)>=.30]
                        matched.append(dict(class_name=correct,xyxy=box,matched=correct in hits,cone_as_person=correct=='traffic_cone' and 'person' in hits))
                    rec['interpolated_identity_evidence']=matched
                    stable.append(dict(frame=idx,t_s=sec,cone_as_person=any(s['cone_as_person'] for s in matched),
                                    person_missed=not matched[0]['matched'],left_cone_missed=not matched[1]['matched'],
                                    right_cone_missed=not matched[2]['matched']))
                if idx in {0,480,1980,2464,435,2950,1380,1410,1440,1470,1500,1640}:
                    canvas=road_user_image(bgr).copy()
                    for det in objects:
                        x,y,X,Y=map(int,det['xyxy']);color={'person':(60,210,60),'traffic_cone':(25,150,250),'stop sign':(245,190,45)}[det['class_name']]
                        cv2.rectangle(canvas,(x,y),(X,Y),color,2)
                        cv2.putText(canvas,f"{det['class_name']} {det['confidence']:.2f}",(x,max(y-4,12)),0,.43,color,1,cv2.LINE_AA)
                    for label in rec.get('interpolated_identity_evidence',[]):
                        x,y,X,Y=map(int,label['xyxy']);cv2.rectangle(canvas,(x,y),(X,Y),(255,255,255),1)
                    cv2.imwrite(str(out/f'{bagname}_{idx:04}.jpg'),canvas)
                stream.write(json.dumps(rec)+'\n')
        summary={'ranges_inclusive':ranges,'stop_regression_against_archived_original':agreement}
        if args.compare_single_frame:
            summary['stop_identical_single_frame_reference']=dict(images=agreement['frames'],mismatch_frames=single_disagreements)
        if stable:
            summary['night_same_scene']={'frames':len(stable),'start_s':stable[0]['t_s'],'end_s':stable[-1]['t_s'],
                'anchor_frames':[1380,1440,1500],'association_iou':.30,'method':'linearly interpolated box, checked against sampled RGB; temporal track association, not independent AP',
                'stability_consecutive_frames':3,
                'longest_consecutive_frames':{key:longest(stable,key) for key in ('cone_as_person','person_missed','left_cone_missed','right_cone_missed')},
                'cone_as_person_frames':sum(x['cone_as_person'] for x in stable)}
        scores[bagname]=summary
    (out/'summary.json').write_text(json.dumps(scores,indent=2)+'\n')
    print(json.dumps(scores,indent=2))


if __name__=='__main__':main()
