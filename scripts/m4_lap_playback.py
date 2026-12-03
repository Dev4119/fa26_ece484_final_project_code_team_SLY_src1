"""Check both exported MP4 streams and extract actual standstill/resumption evidence."""
import argparse
import bisect
import json
from pathlib import Path

import cv2
import numpy as np


def load_lines(path):
    with path.open() as f:
        return [json.loads(l) for l in f if l.strip()]


def get_events(telemetry):
    records=[]
    for n in sorted({int(r['stop_count']) for r in telemetry if int(r['stop_count'])>0}):
        hold=[r for r in telemetry if int(r['stop_count'])==n and r['state']=='STOP_HOLD' and abs(r['measured'])<=.001]
        restart=next((i for i,r in enumerate(telemetry) if int(r['resume_count'])==n),None)
        moving=None
        if restart is not None:
            for r in telemetry[restart:]:
                if int(r['resume_count'])!=n or int(r['stop_count'])!=n:break
                if r['measured']>=.05:
                    moving=r
                    break
        # Use the middle of an observed standstill for a legible shot and the first measured roll for resume.
        for label,r in [('standstill',hold[len(hold)//2] if hold else None),('resumed',moving)]:
            if r:
                records.append(dict(encounter=n,event=label,stamp_ns=round(r['odom_stamp']*1e9),
                    state=r['state'],measured_m_s=r['measured'],x=r['x'],y=r['y']))
    return records


def audit(out):
    cv2.setNumThreads(1)
    times=load_lines(out/'media_timestamps.jsonl')
    timeline=[r['target_ns'] for r in times]
    events=get_events(load_lines(out/'telemetry.jsonl'))
    for e in events:
        j=bisect.bisect_left(timeline,e['stamp_ns'])
        slots=range(max(0,j-1),min(j+1,len(timeline)))
        i=min(slots,key=lambda i:abs(e['stamp_ns']-timeline[i]))
        e.update(slot=i,video_time_s=i/json.loads((out/'media_summary.json').read_text())['fps'],
                 camera=times[i])
    evidence=out/'traffic_event_frames'
    if events:evidence.mkdir(exist_ok=True)
    pair={}
    videos={}
    for key in ['first_person','third_person']:
        c=cv2.VideoCapture(str(out/(key+'.mp4')))
        if not c.isOpened():raise RuntimeError('Unreadable stream '+key)
        fps=c.get(cv2.CAP_PROP_FPS)
        n=0
        while c.grab():
            for e in events:
                if e['slot']!=n:continue
                ok,img=c.retrieve()
                if not ok:raise RuntimeError('Cannot decode event frame')
                name=f"stop_{e['encounter']:02}_{e['event']}"
                cv2.imwrite(str(evidence/(name+'_'+key+'.jpg')),img,[cv2.IMWRITE_JPEG_QUALITY,95])
                pair.setdefault(name,[]).append(img)
            n+=1
        videos[key]=dict(decoded_frames=n,declared_frames=int(c.get(cv2.CAP_PROP_FRAME_COUNT)),
                fps=fps,duration_s=n/fps if fps else None,width=int(c.get(cv2.CAP_PROP_FRAME_WIDTH)),
                height=int(c.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        c.release()
    for name,imgs in pair.items():
        if len(imgs)!=2:continue
        h=480
        panels=[cv2.resize(img,(round(img.shape[1]*h/img.shape[0]),h),interpolation=cv2.INTER_AREA) for img in imgs]
        cv2.imwrite(str(evidence/(name+'_pair.jpg')),np.hstack(panels),[cv2.IMWRITE_JPEG_QUALITY,93])
    a,b=videos.values()
    report=dict(matched=a['decoded_frames']==b['decoded_frames']==len(times)>0 and
        abs(a['fps']-b['fps'])<1e-6 and all(v['decoded_frames']==v['declared_frames'] for v in videos.values()),
        videos=videos,logged_slots=len(times),events=events,
        method='Decode both actual encoded streams. Pick measured |v| <= 0.001 m/s during STOP_HOLD; resumed shot uses first measured v >= 0.05 m/s after resume_count advanced.')
    (out/'media_playback_audit.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(matched=report['matched'],videos=videos,observed_events=len(events))))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    if not audit(p.parse_args().out)['matched']:raise SystemExit(1)

