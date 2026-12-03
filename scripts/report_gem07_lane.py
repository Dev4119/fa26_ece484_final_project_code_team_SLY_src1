#!/usr/bin/env python3
"""Compare independent full passes and archive frame-aligned evidence for GEM07."""
import argparse
from collections import Counter
from itertools import groupby
import json
from pathlib import Path
import subprocess

def read(path):
    with path.open() as f:
        return [json.loads(line) for line in f]

def runs(rows,key):
    groups=[]
    for value,items in groupby(rows,key=key):
        part=list(items)
        groups.append(dict(value=value,start=part[0]['t'],last=part[-1]['t'],frames=len(part),
                           sample_span_s=(part[-1]['stamp_ns']-part[0]['stamp_ns'])*1e-9))
    return groups

def first(rows, predicate):
    return next((r for r in rows if predicate(r)),None)

def minimal(r):
    return {k:r[k] for k in ('i','t','reason','speed','steering','mode','selected','target')}

def review_model(rows,diag,old):
    if len(rows)!=3870 or len(diag)!=len(rows) or len(old)!=len(rows):
        raise ValueError('incomplete frame sequence')
    assert all(a['stamp_ns']==b['stamp_ns']==c['stamp_ns'] for a,b,c in zip(rows,diag,old))
    keys=('valid','path','speed','steering','reason','target','selected','mode','roles','observed','pixel_reason')
    differences={k:sum(r[k]!=d[k] for r,d in zip(rows,diag)) for k in keys}
    assert not any(differences.values()), differences
    if not all(isinstance(d['footprint'],dict) and d['footprint'].get('sides') is not None for d in diag):
        raise ValueError('missing actual passive diagnostic observations')
    groups=runs(rows,lambda r:r['valid'])
    actual=next((g for g in groups if g['value']),None)
    loss=next((g for g in groups if actual and g['start']>actual['start'] and not g['value']),None)
    earliest={}
    for r,o in zip(rows,old):
        oc=o['new']
        mismatch={
            'first_validity_difference':r['valid']!=oc['valid'],
            'first_common_valid_target_difference':r['valid'] and oc['valid'] and
                any(abs(a-b)>1e-6 for a,b in zip(r['target'],oc['target_rear_m'])),
            'first_speed_or_steering_difference':abs(r['speed']-oc['speed'])>1e-6 or abs(r['steering']-oc['steering_angle'])>1e-6}
        for kind,v in mismatch.items():
            if v and kind not in earliest:
                earliest[kind]=dict(current=minimal(r),offline={k:oc.get(k) for k in
                    ('reason','valid','speed','steering_angle','target_rear_m','observation_mode','mode')})
    ds=[d['footprint'] for d in diag]
    footprint={}
    for station in ('front','preview'):
        statuses=[d[station+'_status'] for d in ds]
        measured=[d[station+'_margin_m'] for d in ds if d[station+'_margin_m'] is not None]
        crossing=[dict(i=r['i'],t=r['t'],margin=d[station+'_margin_m']) for r,d in zip(rows,ds) if d[station+'_status']=='CROSSING']
        # An unknown interval breaks a measured crossing; it cannot prove a recovery.
        episodes=runs(diag,lambda d:d['footprint'][station+'_status'])
        cross_runs=[]
        for i,g in enumerate(episodes):
            if g['value']=='CROSSING':
                cross_runs.append(dict(**g,seen_return=i+1<len(episodes) and episodes[i+1]['value']=='INSIDE'))
        footprint[station]=dict(status=dict(Counter(statuses)),min_margin_m=min(measured,default=None),
                max_crossing_m=max((-x['margin'] for x in crossing),default=0.0) if measured else None,observed_crossings=cross_runs)
    return dict(frames=len(rows),valid=sum(r['valid'] for r in rows),pixel_pair=sum(r['vision'] for r in rows),
                has_candidates=sum(bool(r['candidates']) for r in rows),mode=dict(Counter(r['mode'] for r in rows)),
                valid_runs=groups,longest_invalid=max((g for g in groups if not g['value']),key=lambda g:g['sample_span_s']),
                first_loss=minimal(first(rows,lambda r:r['t']==loss['start'])) if loss else None,
                recovered_after_loss=bool(loss and any(g['start']>loss['last'] and g['value'] for g in groups)),
                control_reason=dict(Counter(r['reason'] for r in rows)),diagnostic_mismatches=differences,footprint=footprint,
                offline_valid=sum(o['new']['valid'] for o in old),
                offline_motion_cache=sum(o['new'].get('observation_mode')=='predicted_cached_path' for o in old),
                offline_comparison=earliest)

def ass_time(i):
    cs=i*100//30
    return f'{cs//360000}:{cs//6000%60:02d}:{cs//100%60:02d}.{cs%100:02d}'

def video(out,models):
    # Independent panels carry the recorded acquisition time. No interpolated detections.
    header="""[Script Info]
ScriptType: v4.00+
PlayResX: 1536
PlayResY: 604
[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: base,DejaVu Sans Mono,16,&H00F6F4EC,&H00FFFFFF,&H00000000,&H00000000,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1
[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    events=[]
    def add(i,j,txt):
        events.append(f'Dialogue: 0,{ass_time(i)},{ass_time(j)},base,,0,0,0,,{txt}')
    for j,data in enumerate(models):
        x=j*768+12
        dx=j*768+350
        def screen(a):
            return dx+round(19*max(0.,min(a,20.)))
        def bar(i,a,b,y,color,w=3):
            left,right=screen(a),screen(b)
            add(i,i+1,rf'{{\an7\pos(0,0)\1c&H{color}&\p1}}m {left} {y} l {right} {y} {right} {y+w} {left} {y+w}{{\p0}}')
        for i,r in enumerate(data):
            d=r['footprint']
            margin=d['preview_margin_m']
            prev=f'{margin:+.2f} m' if margin is not None else 'unknown'
            text=rf'{{\pos({x},522)}}Bumper at 3.13 m: {d["front_status"].lower()}   7 m preview: {prev}'
            add(i,i+1,text)
            for role,y,color in [('left',558,'64C678'),('right',570,'4EA7F2')]:
                side=d['sides'][role]
                endpoints=side['support_x_m']
                if endpoints:
                    bar(i,*endpoints,y,color)
            for dist in (3.1254,7.):
                bar(i,dist,dist+.08,551,'BBBBBB',23)
        add(0,len(data),rf'{{\pos({x},550)}}Observed boundary span (L/R)')
        for dist,tick in ((0,'0'),(3.1254,'3.13'),(7.,'7'),(20.,'20 m')):
            add(0,len(data),rf'{{\pos({screen(dist)-8},577)}}{tick}')
    (out/'footprint.ass').write_text(header+'\n'.join(events)+'\n')
    subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-nostdin','-y',
        '-i','v3_diag_frames.mp4','-i','night_diag_frames.mp4','-filter_complex',
        'hstack=inputs=2,pad=1536:604:0:0:color=0x151a1c,ass=footprint.ass',
        '-c:v','libx264','-threads','5','-preset','veryfast','-crf','20','-pix_fmt','yuv420p',
        '-movflags','+faststart','dusk_v3_vs_night.mp4'],cwd=out,check=True)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('previous',type=Path)
    ap.add_argument('--video',action='store_true')
    a=ap.parse_args()
    results={}; models=[]; diagnostics=[]
    for name,archive in [('v3','full_v3.jsonl'),('night','full_candidate.jsonl')]:
        new=read(a.out/(name+'.jsonl'))
        diag=read(a.out/(name+'_diag.jsonl'))
        old=read(a.previous/archive)
        results[name]=review_model(new,diag,old)
        models.append(new);diagnostics.append(diag)
        del old
    assert [r['stamp_ns'] for r in models[0]]==[r['stamp_ns'] for r in models[1]]
    results['model_disagreements']=runs([dict(t=v['t'],stamp_ns=v['stamp_ns'],value=(v['valid'],n['valid']))
            for v,n in zip(*models)],lambda r:r['value'])
    (a.out/'lane_summary.json').write_text(json.dumps(results,indent=2))
    if a.video: video(a.out,diagnostics)

if __name__=='__main__':
    main()
