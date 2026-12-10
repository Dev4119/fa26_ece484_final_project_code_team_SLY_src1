"""Score the accepted lookahead against the real Highbay lane mesh, offline."""
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def read_lines(file):
    with file.open() as stream:
        for line in stream:
            yield json.loads(line)


def boundaries(mesh):
    root=ET.parse(mesh)
    lanes=[]
    for side in ('Left','Right'):
        name='Lane_'+side
        arr=root.find(f'.//{{*}}geometry[@id="{name}-mesh"]//{{*}}float_array')
        matrix=root.find(f'.//{{*}}node[@id="{name}"]/{{*}}matrix')
        xyz=np.fromstring(arr.text,sep=' ').reshape(-1,4,3).mean(axis=1)
        T=np.fromstring(matrix.text,sep=' ').reshape(4,4)
        lanes.append((xyz@T[:3,:3].T+T[:3,3])[:,:2])
    return lanes


def audit(folder,mesh):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    run=json.loads((folder/'acceptance.json').read_text())
    left,right=boundaries(mesh)
    center=(left+right)/2
    d=np.roll(center,-1,axis=0)-center
    lengths=np.linalg.norm(d,axis=1)
    stations=np.r_[0,np.cumsum(lengths)]
    def project(xy):
        u=np.clip(((xy-center)*d).sum(axis=1)/np.maximum(lengths**2,1e-9),0,1)
        foot=center+d*u[:,None]
        i=np.linalg.norm(foot-xy,axis=1).argmin()
        return i,u[i],stations[i]+u[i]*lengths[i],np.linalg.norm(foot[i]-xy)
    rows=list(read_lines(folder/'telemetry.jsonl'))
    ts=[r['odom_stamp'] for r in rows]
    poses,pose_stamps=rows,ts
    pose_source='task telemetry'
    if 'field_exits' in run:
        # The scoring window uses the task clock. Render-time poses come from
        # independent 50 Hz simulation odometry, including between status ticks.
        poses=[]
        for sample in read_lines(folder/'media_odom.jsonl'):
            qx,qy,qz,qw=sample['q']
            yaw=math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
            poses.append(dict(odom_stamp=sample['stamp_ns']/1e9,
                              x=sample['xyz'][0],y=sample['xyz'][1],yaw=yaw))
        pose_stamps=[p['odom_stamp'] for p in poses]
        if not pose_stamps or any(b<a for a,b in zip(pose_stamps,pose_stamps[1:])):
            raise ValueError('Invalid independent odometry sequence')
        pose_source='/odom'
    first=ts[0]; modes=Counter(); failures=[]; mismatches=0; peak_deviation=0.
    for fr in read_lines(folder/'lane_trace.jsonl'):
        control=fr['control'] or {}
        if not control.get('valid') or not control.get('target_rear_m'):continue
        t=fr['stamp_ns']*1e-9
        if t<first or t>ts[-1]:continue
        j=bisect_left(pose_stamps,t)
        ix=min((max(0,j-1),min(j,len(poses)-1)),key=lambda a:abs(pose_stamps[a]-t))
        r=poses[ix]
        if abs(pose_stamps[ix]-t)>.075:
            mismatches+=1
            continue
        pos=np.array((r['x'],r['y']))
        _,_,s,_=project(pos)
        window=run.get('section',{})
        if window:
            s=window['entry_station_m']+math.remainder(s-window['entry_station_m'],stations[-1])
            if not window['entry_station_m']<=s<=window['exit_station_m']:continue
        x,y=control['target_rear_m']
        yaw=r['yaw'];c,si=math.cos(yaw),math.sin(yaw)
        target=pos+np.array(((x-.87)*c-y*si,(x-.87)*si+y*c))
        i,u,goal,e=project(target)
        width=np.linalg.norm((1-u)*(left[i]-right[i])+u*(left[(i+1)%len(left)]-right[(i+1)%len(left)]))
        forward=math.remainder(goal-s,stations[-1])
        modes[control.get('observation_mode','unknown')]+=1
        peak_deviation=max(peak_deviation,float(e))
        if e>=width/2 or not -.1<=forward<=10.:
            failures.append({'capture_s':t,'cross_track_m':float(e),'station_delta_m':float(forward)})
    out=dict(matched_targets=sum(modes.values()),modes=dict(modes),max_center_offset_m=peak_deviation,
             wrong_corridor_targets=len(failures),examples=failures[:10],unmatched_timestamps=mismatches,
             pose_source=pose_source, method='target at acquisition time in simulated world; original lane width and forward route station')
    (folder/'target_audit.json').write_text(json.dumps(out,indent=2)+'\n')
    t=np.asarray(ts)-first
    fig,ax=plt.subplots(figsize=(8,3.3),layout='constrained')
    ax.plot(t,[float(r['measured']) for r in rows],label='Measured',lw=1.5)
    ax.plot(t,[float(r['speed']) for r in rows],label='Requested',lw=1.,alpha=.8)
    ax.set(xlabel='Simulation time after enable (s)',ylabel='Speed (m/s)',title=run.get('marking_section',run['case']))
    ax.grid(alpha=.25);ax.legend()
    fig.savefig(folder/'speed.png',dpi=145);plt.close(fig)
    return out

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--mesh',type=Path,default=Path('/workspace/gem_simulator/gem_gazebo/models/highbay_track/meshes/highbay_track.dae'))
    a=parser.parse_args()
    print(json.dumps(audit(a.folder,a.mesh)))
