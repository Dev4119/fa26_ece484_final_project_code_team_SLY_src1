"""Plot independent measured motion and STOP events after a closed-loop trial."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def series(folder, filename):
    with (folder/filename).open() as stream:
        return [json.loads(line) for line in stream]


def make_report(folder):
    folder=Path(folder)
    telemetry=series(folder,'telemetry.jsonl')
    route=series(folder,'route_scores.jsonl')
    meta=json.loads((folder/'lap_scoring_geometry.json').read_text())
    data=json.loads((folder/'acceptance.json').read_text())
    t0=json.loads((folder/'armed.json').read_text())['sim_stamp']
    hull=np.array(json.loads((folder/'footprint.json').read_text())['hull'])
    t=np.array([r['odom_stamp']-t0 for r in telemetry])
    speed=np.array([r['measured'] for r in telemetry])
    fig,axes=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
    axes[0].plot(t,[float(r['speed']) for r in telemetry],label='Requested',color='#b85522',lw=1)
    axes[0].plot(t,speed,label='Measured odometry',color='#14576a',lw=1)
    axes[0].set_ylabel('Speed (m/s)')
    axes[0].legend(ncol=2)
    axes[1].plot([r['t']-t0 for r in route],[r['progress_m'] for r in route],color='#14576a')
    axes[1].set_ylabel('Course progress (m)')
    for cross in data['finish_crossings_s']:
        for ax in axes:
            ax.axvline(cross-t0,ls=':',color='#657680')
    nose=[]
    for r in telemetry:
        front_x=r['x']+float(np.max(hull[:,0]*np.cos(r['yaw'])-hull[:,1]*np.sin(r['yaw'])))
        nose.append(meta['stop_line_x']-front_x if r['state'] in ('STOP_APPROACH','STOP_HOLD','RESUME') else np.nan)
    axes[2].plot(t,nose,color='#80394f')
    axes[2].axhspan(.3,.7,color='#95c798',alpha=.45,label='Acceptance window')
    axes[2].set_ylabel('Bumper to line (m)')
    axes[2].legend()
    axes[2].set_xlabel('Simulation seconds since enable')
    for stop in data['timed_stops']:
        for ax in axes:
            ax.axvspan(stop['approach_s']-t0,stop['resume_s']-t0,color='#d78b50',alpha=.10)
    for ax in axes:
        ax.grid(alpha=.2);ax.margins(x=.01)
    fig.suptitle('Highbay '+data['case'].replace('_',' ')+'  ·  measured trajectory')
    fig.savefig(folder/'speed_distance.png',dpi=150)
    plt.close(fig)
    timings=series(folder,'detection_latency.jsonl') if (folder/'detection_latency.jsonl').exists() else []
    metrics={}
    for key in ('worker_wait_ms','processing_wall_ms','capture_to_publish_ms','image_gap_ms'):
        values=[r[key] for r in timings if r.get(key) is not None and r['t']>=t0]
        if values:
            metrics[key]=dict(zip(('median','p95','max'),map(float,np.percentile(values,[50,95,100]))))
    latency=dict(samples=len(timings),stats=metrics,
                 clock_note='Processing is wall time. Capture to publish and frame gaps use ROS simulation time.')
    (folder/'latency_summary.json').write_text(json.dumps(latency,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    make_report(p.parse_args().folder)
