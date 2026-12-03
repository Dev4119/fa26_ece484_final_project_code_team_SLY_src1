"""Score observer-only rendered boxes against the timestamped, published driving detections."""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import json
from pathlib import Path

from m4_lap_node import digest


def records(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def overlap(a, b):
    w = max(0., min(a[2], b[2])-max(a[0], b[0]))
    h = max(0., min(a[3], b[3])-max(a[1], b[1]))
    area = w*h
    return area/max(1., (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-area)


def run(folder):
    acceptance_path = folder/'acceptance.json'
    result = json.loads(acceptance_path.read_text())
    if result['engineering_probe']:
        raise ValueError('Development probes cannot qualify later trials')
    start = json.loads((folder/'armed.json').read_text())['sim_stamp']
    end = json.loads((folder/'end.json').read_text())['sim_stamp']
    raw_times = sorted({f['t'] for f in records(folder/'raw_candidates.jsonl') if start<=f['t']<=end})
    if not raw_times:
        raise ValueError('No inference timestamps')
    by_time=defaultdict(list)
    for det in records(folder/'objects.jsonl'):
        box = det.get('xyxy')
        if box is not None:
            by_time[det['t']].append((det['name'],json.loads(box) if isinstance(box,str) else box))
    matched=Counter()
    visible=Counter()
    confusion=[]
    both_frames=0
    aligned_frames=0
    truth_frames=0
    previous=None
    largest_gap=0.
    first_aligned=None
    current=[]
    actual_stamps=set()
    for frame in records(folder/'front_truth.jsonl'):
        t=frame['stamp_ns']*1e-9
        if t<start or t>end:
            continue
        truth_frames+=1
        i=bisect_left(raw_times,t)
        choices=raw_times[max(i-1,0):i+1]
        if not choices:
            continue
        stamp=min(choices,key=lambda v:abs(v-t))
        if abs(stamp-t)>.065 or stamp in actual_stamps:
            continue
        actual_stamps.add(stamp)
        aligned_frames+=1
        if first_aligned is None:
            first_aligned=t
        largest_gap=max(largest_gap,t-(previous if previous is not None else start))
        truth=frame['boxes']
        detections=by_time[stamp]
        correct=set()
        wrong=[]
        used=set()
        for gt in truth:
            cls,box=gt['class_name'],gt['xyxy']
            if cls not in ('person','traffic_cone'):
                continue
            visible[cls]+=1
            pairs=[(overlap(box,b),j) for j,(c,b) in enumerate(detections) if c==cls and j not in used]
            if pairs and max(pairs)[0]>=.5:
                used.add(max(pairs)[1]);matched[cls]+=1;correct.add(cls)
            if cls=='traffic_cone':
                for name,pred in detections:
                    if name=='person' and overlap(box,pred)>=.3 and not any(
                            other['class_name']=='person' and overlap(other['xyxy'],pred)>=overlap(box,pred)
                            for other in truth):
                        wrong.append(box)
        if len(correct)==2:
            both_frames+=1
        next_tracks=[]
        for box in wrong:
            prior=max((length for b,length in current if overlap(b,box)>.25),default=0) if (
                previous is not None and t-previous<.45) else 0
            next_tracks.append((box,prior+1))
            if prior+1>=3:
                confusion.append(dict(t=t,inference_stamp=stamp,box=box,consecutive=prior+1))
        current=next_tracks
        previous=t
    issues=[]
    if aligned_frames==0 or not truth_frames:
        issues.append('NO_SYNCHRONIZED_RENDER_LABELS')
    # A group of frames must actually show both classes, including correct labels.
    if not result.get('local_pose') and result['case'] in ('bend','repeat','two_laps') and both_frames<3:
        issues.append('INSUFFICIENT_PERSON_CONE_COOBSERVATION')
    if confusion:
        issues.append('STABLE_CONE_AS_PERSON')
    media=json.loads((folder/'media_summary.json').read_text())
    for video in ('first_person.mp4','third_person.mp4'):
        if not (folder/video).is_file() or (folder/video).stat().st_size<4096:
            issues.append('MISSING_VIDEO_'+video)
    if not (folder/'media_timestamps.jsonl').is_file():
        issues.append('MISSING_VIDEO_TIMESTAMPS')
    if media.get('passed') is False:
        issues.append('MEDIA_ALIGNMENT')
    audit=dict(truth_frames=truth_frames,aligned_frames=aligned_frames,
               visible_instances=dict(visible),matched_iou50=dict(matched),both_correct_frames=both_frames,
               stable_cone_as_person_frames=confusion,raw_inference_frames=len(raw_times),
               max_clock_difference_s=.065,largest_unobserved_gap_s=max(largest_gap,end-previous if previous is not None else end-start),
               primary_truth_to_output_fraction=aligned_frames/truth_frames if truth_frames else 0.,
               rule='Three consecutive source-matched truth frames on the same cone with person IoU >= 0.3. Correct class matches require IoU >= 0.5.',
               issues=issues)
    (folder/'object_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    result['observation_issues']=issues
    result['passed']=bool(result.get('driving_passed') and result.get('successful_enables')==1
                          and not result.get('driving_issue') and not issues)
    result['evidence_sha256']={f:digest(folder/f) for f in ('object_audit.json','media_summary.json','driving_version.json')}
    acceptance_path.write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    verdict=run(args.folder)
    print(json.dumps(verdict,indent=2))
    raise SystemExit(0 if verdict['passed'] else 1)
