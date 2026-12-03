#!/usr/bin/env python3
"""Read-only, causal GEM07 clearance and stop-face audit. No driving publishers."""
import argparse
from bisect import bisect_right
from collections import Counter
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
import yaml

from evaluate_stop_range import message, overlay
from sly_lane_following.m4_path_scan import path_clearance
from sly_lane_following.m4_mission import HighbayMission, Lane
from sly_lane_following.stop_range import _MOUNTS, _points, project_cloud, select_face


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def read_lines(path):
    return [json.loads(line) for line in path.open()]


def topic_index(db, name):
    # Also index receipt time. A scan recorded after an RGB cannot support that image.
    rows = db.execute("SELECT timestamp,id,substr(data,1,12) FROM messages "
                      "WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY timestamp,id", (name,))
    entries = []
    for rx, key, header in rows:
        if header[:2] != b'\x00\x01':
            raise ValueError(f'Unexpected CDR header in message {key}')
        sec, nsec = struct.unpack_from('<iI', header, 4)
        entries.append((rx, key, sec * 10**9 + nsec))
    return entries


def causal_faces(args, db, images, clouds):
    labels = read_lines(args.detections)
    if len(labels) != len(images):
        raise ValueError('Incomplete detection trace')
    info = topic_index(db, '/oak/rgb/camera_info')
    cloud_rx = [entry[:2] for entry in clouds]
    info_rx = [entry[:2] for entry in info]
    bridge = CvBridge()

    @lru_cache(maxsize=4)
    def projected(key, calibration):
        k, d, model, w, h, frame = calibration
        ci = CameraInfo()
        ci.k, ci.d, ci.distortion_model, ci.width, ci.height = list(k), list(d), model, w, h
        ci.header.frame_id = frame
        return project_cloud(message(db, key, PointCloud2), ci, 'e4')

    rows = []
    example_saved = False
    for (rx, key, ns), rec in zip(images, labels):
        assert rec['stamp_ns'] == ns
        stamp = (ns - images[0][2]) * 1e-9
        row = dict(frame=rec['frame'], stamp_ns=ns, t=stamp)
        boxes = [det for det in rec['detections'] if det['class_name'] == 'stop sign']
        if boxes:
            ci_end = bisect_right(info_rx, (rx, key))
            cloud_end = bisect_right(cloud_rx, (rx, key))
            available = clouds[max(0, cloud_end - 8):cloud_end]
            cam = min(info[max(0, ci_end - 12):ci_end], key=lambda e: abs(e[2]-ns), default=None)
            cloud = min(available, key=lambda e: abs(e[2]+50_000_000-ns), default=None)
            raw = bridge.imgmsg_to_cv2(message(db, key, Image), desired_encoding='bgr8')
            projection = None
            if cam is None or abs(cam[2] - ns) > 100_000_000:
                reason = 'CAMERA_INFO_MISSING_OR_STALE'
            elif cloud is None or abs(cloud[2] - ns) > 150_000_000:
                reason = 'NO_FRESH_CLOUD'
            else:
                ci = message(db, cam[1], CameraInfo)
                projection = projected(cloud[1], (tuple(ci.k), tuple(ci.d), ci.distortion_model,
                                                   ci.width, ci.height, ci.header.frame_id))
            results = []
            for det in boxes:
                if projection is None:
                    result = dict(valid=False, reason=reason)
                else:
                    result, selected = select_face(projection, det['xyxy'], ns, bgr=raw)
                    if result['valid'] and 73 <= stamp < 74 and not example_saved:
                        import cv2
                        pane = overlay(raw, projection, det['xyxy'], selected, result)
                        if not cv2.imwrite(str(args.output/'stop_face.png'), pane):
                            raise IOError('Could not write STOP evidence')
                        example_saved = True
                results.append(dict(result, xyxy=det['xyxy'], confidence=det['confidence']))
            row.update(scan_ns=cloud[2] if cloud else None, faces=results)
        else:
            row.update(scan_ns=None, faces=[])
        rows.append(row)
    save_json(args.output/'source.json', dict(
        detection_sha256=hashlib.sha256(args.detections.read_bytes()).hexdigest(),
        bag_metadata_sha256=hashlib.sha256((args.bag/'metadata.yaml').read_bytes()).hexdigest(),
        raw_images=len(images), scans=len(clouds), input_file=next(args.bag.glob('*.db3')).name,
        source_timing='Bag receipt order, exact image header, last 12 CameraInfo and last 8 cloud arrivals',
        rgb_replay='All frames; computation latency and DDS drops are outside this offline comparison'))
    (args.output/'faces.jsonl').write_text(''.join(json.dumps(r, allow_nan=False)+'\n' for r in rows))


def base_geometry(cloud, path, front, rear):
    # Independent inspection of the fixed filters. Always score with path_clearance().
    xyz, _ = _points(cloud)
    finite = np.isfinite(xyz).all(axis=1)
    raw = xyz[finite & (np.square(xyz[:, :2]).sum(axis=1)<25**2)]
    transform = _MOUNTS['e4'][2].astype(np.float32)
    raw = raw @ transform[:3, :3].T + transform[:3, 3]
    base = raw[(raw[:, 0]>front) & (raw[:, 0]<18) & (np.abs(raw[:, 1])<13)]
    ground_z = -.268
    height = base[:, 2] - ground_z
    usable = (height > -.18) & (height < 2.3)
    radius = np.hypot(base[:, 0], base[:, 1])
    floor = usable & (np.abs(height)<.11) & (radius<16)
    route = np.array([(0.,0.)]+[(x-rear, y) for x,y in path if x>rear])
    route = route[np.r_[True, np.linalg.norm(np.diff(route, axis=0),axis=1)>.01]]
    station = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(route,axis=0),axis=1))]
    gate = None
    counts = None
    zband = None
    if floor.any() and len(route)>1:
        s = min(station[-1], float(radius[floor].min()))
        gate = np.array([np.interp(s, station, route[:,j]) for j in (0,1)])
        direction = math.atan2(gate[1],gate[0])
        span = math.atan2(.86, np.linalg.norm(gate))
        relative = np.arctan2(base[:,1],base[:,0])-direction
        bounds = np.array([-1.,-1./3,1./3,1.])*span
        counts = [int(np.count_nonzero(floor & (relative>lo) & (relative<=hi)))
                  for lo, hi in zip(bounds, bounds[1:])]
        # Inspect ALL returns in the angular footprint, including points excluded by height.
        in_footprint = (relative>bounds[0]) & (relative<=bounds[-1]) & (radius<16)
        z = base[in_footprint, 2]
        zband = np.percentile(z,[0,10,50,90]).tolist() if len(z) else None
    detail = dict(raw_total=len(xyz), raw_finite=int(finite.sum()), radial_25m=len(raw),
                  front_lateral_roi=len(base), height_roi=int(usable.sum()), floor_all_bearings=int(floor.sum()),
                  path_length_m=float(station[-1]), floor_bins=counts, footprint_base_z_min_p10_p50_p90=zband)
    return detail, (base, floor, route, gate)


def scan_plot(path, cloud_ns, geometry, row, front):
    base, floor, route, gate = geometry
    fig, (side, top) = plt.subplots(1, 2, figsize=(12,4.8), constrained_layout=True)
    side.scatter(base[::3,0],base[::3,2],s=.5,c='#8395a7',rasterized=True,label='raw front ROI (1 in 3)')
    side.axhspan(-.378,-.158,color='#9fdbad',alpha=.5,label='nominal floor band')
    side.scatter(base[floor,0],base[floor,2],s=4,c='#19854f',label='accepted floor')
    side.axhline(-.268,lw=1,color='#177841')
    side.set(xlabel='base x forward (m)', ylabel='base z up (m)', xlim=(0,18),ylim=(-.8,1.6),title='Side view, before height filtering')
    side.legend(fontsize=8,loc='upper left')
    top.scatter(base[::3,0],base[::3,1],s=.4,c='#a4b0be',rasterized=True)
    top.scatter(base[floor,0],base[floor,1],s=4,c='#19854f',label='accepted floor (all bearings)')
    top.plot(route[:,0],route[:,1],lw=2,color='#6546b5',label='path incl. near-tangent link')
    top.axvline(front,color='#985a2e',lw=1,ls='--',label='front bumper')
    if gate is not None:
        ang = np.arctan2(gate[1], gate[0]); span = np.arctan2(.86, np.linalg.norm(gate))
        for edge in [-1.,-1./3,1./3,1.]:
            a = ang + edge*span
            top.plot([0,16*np.cos(a)],[0,16*np.sin(a)],lw=1,c='#208caa')
    top.set(xlabel='base x forward (m)', ylabel='base y left (m)', xlim=(0,18),ylim=(-12,12),title='Top view, path and floor-test sectors')
    top.set_aspect('equal', adjustable='box')
    top.legend(fontsize=8,loc='upper left')
    fig.suptitle(f"{row['t']:.3f} s    {row['reason']}    total floor {row['floor_all_bearings']}    sector counts {row['floor_bins']}")
    fig.savefig(path,dpi=140)
    plt.close(fig)


def audit_scans(args, db, images, clouds, paths):
    cfg = yaml.safe_load(args.config.read_text())
    front, rear = cfg['front_from_base_m'], cfg['rear_axle_to_base_m']
    image_keys = [entry[:2] for entry in images]
    by_ns = {row['stamp_ns']:row for row in paths}
    if set(by_ns) != set(e[2] for e in images):
        raise ValueError('Path sequence must cover every RGB source timestamp')
    rows, plotted = [], set()
    mission = HighbayMission(front=front, rear=rear, profile='marked_lap')
    for i, (rx, key, ns) in enumerate(clouds):
        last = bisect_right(image_keys, (rx, key)) - 1
        if last < 0:
            continue
        lane_ns = images[last][2]
        lane = by_ns[lane_ns]
        if not lane['valid']:
            continue
        path = lane['path']
        cloud = message(db, key, PointCloud2)
        audit = {}
        clearance, obstacle = path_clearance(cloud, path,'e4',front,rear,audit)
        if path_clearance(cloud, path,'e4',front,rear) != (clearance,obstacle):
            raise ValueError('Diagnostics affected scan decision')
        detail, geometry = base_geometry(cloud, path, front, rear)
        if detail['floor_bins'] != audit.get('floor_bins'):
            raise ValueError(f'Independent floor reconstruction differs at scan {i}')
        if cloud.header.frame_id != _MOUNTS['e4'][0]:
            reason = 'FRAME_MISMATCH'
        elif not detail['height_roi']:
            reason = 'NO_FRONT_RETURNS'
        elif detail['path_length_m']<=.01:
            reason = 'NO_ROUTE_LENGTH'
        elif not detail['floor_all_bearings']:
            reason = 'NO_FLOOR_ANY_BEARING'
        elif min(detail['floor_bins']) < 2:
            reason = 'INSUFFICIENT_FLOOR_IN_PATH_SECTORS'
        else:
            reason = 'SUPPORTED'
        mission.scan(ns*1e-9,clearance,obstacle)
        fault = mission._clearance_fault()   # is rest-speed gate already sufficient to reject?
        row = dict(scan=i, scan_ns=ns, t=(ns-images[0][2])*1e-9, frame=last,
                   frame_id=cloud.header.frame_id, point_layout=[cloud.width,cloud.height],
                   lane_ns=lane_ns, scan_minus_lane_source_ms=(ns-lane_ns)*1e-6,
                   scan_minus_lane_receipt_ms=(rx-images[last][0])*1e-6,
                   reason=reason, clearance_m=clearance,
                   obstacle_m=obstacle if obstacle is not None and math.isfinite(obstacle) else None,
                   obstacle_result='unknown' if obstacle is None else ('no_observed_hit' if math.isinf(obstacle) else 'hit'),
                   rest_speed_clearance_gate=fault or 'CLEAR', **detail)
        rows.append(row)
        if reason not in plotted:
            scan_plot(args.output/f'scan_{args.model}_{i:04d}.png', ns, geometry, row, front)
            plotted.add(reason)
    (args.output/f'scans_{args.model}.jsonl').write_text(''.join(json.dumps(r, allow_nan=False)+'\n' for r in rows))
    summary = dict(valid_path_scans=len(rows), all_scans=len(clouds), scans_outside_path=len(clouds)-len(rows),
                   reasons=dict(Counter(r['reason'] for r in rows)), bins=dict(Counter(str(r['floor_bins']) for r in rows)),
                   rest_speed_clearance_gate=dict(Counter(r['rest_speed_clearance_gate'] for r in rows)),
                   supported=sum(r['clearance_m'] is not None for r in rows), diagnostic_disagreements=0,
                   config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                   xyz_vehicle_reference='base_link. Rear-axle path translated by -rear_axle_to_base_m.',
                   ground_z_m=-.268, floor_half_band_m=.11, floor_max_radius_m=16.,
                   first_frame_stamp_ns=images[0][2], pairing='last path by bag receive timestamp,id at scan receipt')
    for key in ('scan_minus_lane_source_ms','scan_minus_lane_receipt_ms','floor_all_bearings','height_roi','obstacle_m'):
        values = [r[key] for r in rows if r[key] is not None]
        if values:
            summary[key+'_min_median_max'] = np.percentile(values,[0,50,100]).tolist()
    zmin = [r['footprint_base_z_min_p10_p50_p90'][0] for r in rows if r['footprint_base_z_min_p10_p50_p90']]
    if zmin:
        summary['angular_footprint_lowest_return_z_min_median_max'] = np.percentile(zmin,[0,50,100]).tolist()
    save_json(args.output/f'clearance_{args.model}.json',summary)


def overlap(args):
    faces = read_lines(args.output/'faces.jsonl')
    by_model = {model:{r['stamp_ns']:r for r in read_lines(args.paths/f'{model}.jsonl')} for model in ('v3','night')}
    alignment = {}
    for model, trace in by_model.items():
        scans = read_lines(args.output/f'scans_{model}.jsonl')
        aligned_stamps = set()
        streak = longest = 0
        first = None
        for r in trace.values():
            if r['valid']:
                lane = Lane(r['stamp_ns'] * 1e-9, r['speed'], r['steering'], r['pixel_reason'],
                            'MODEL_GROUND_PROJECTION', r['mode'], tuple(map(tuple, r['path'])))
                qualifies = not lane.error() and lane.aligned()
            else:
                qualifies = False
            streak = streak + 1 if qualifies else 0
            longest = max(longest, streak)
            if streak >= 3:
                aligned_stamps.add(r['stamp_ns'])
                if first is None:
                    first = r['t']
        aligned_scans = [r for r in scans if r['lane_ns'] in aligned_stamps]
        alignment[model] = dict(first_three_aligned_s=first, longest_aligned_streak_frames=longest,
                                frames_finishing_three_or_more_aligned=len(aligned_stamps),
                                scans_paired_to_aligned_streak=len(aligned_scans),
                                aligned_and_clear_at_rest=sum(r['rest_speed_clearance_gate']=='CLEAR' for r in aligned_scans))
    save_json(args.output/'entry_condition.json', alignment)
    merged = []
    for face in faces:
        ns = face['stamp_ns']
        ranges = [d['forward_m'] for d in face['faces'] if d['valid']]
        merged.append(dict(stamp_ns=ns, t=face['t'], frame=face['frame'], scan_ns=face['scan_ns'],
                           box=bool(face['faces']), range=bool(ranges),forward_m=min(ranges) if ranges else None,
                           **{model:rows[ns]['valid'] for model,rows in by_model.items()}))
    def group(rows):
        values = {}
        for status in ('box','range','v3','night'):
            matched = [r for r in rows if r['range'] and r[status]] if status in by_model else [r for r in rows if r[status]]
            values[status]=dict(frames=len(matched), scans=len({r['scan_ns'] for r in matched if r['scan_ns'] is not None}))
        return values
    window = [r for r in merged if 67<=r['t']<=77]
    save_json(args.output/'stop_overlap.json',dict(full=group(merged),window_67_77=group(window),
              stamp_matching='exact RGB capture stamp; scan identity from already arrived scans',
              counts='v3/night count valid face AND a valid path at that RGB'))
    (args.output/'stop_overlap_frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in merged))
    fig, (top, bottom) = plt.subplots(2,1,figsize=(11,4.5),height_ratios=[1,1.6],constrained_layout=True)
    for ax, subset in ((top,merged),(bottom,window)):
        if ax is top:
            for y, key in enumerate(('v3','night','box','range')):
                x = [r['t'] for r in subset if r[key]]
                ax.scatter(x,[y]*len(x),s=2,label=key)
            ax.set_yticks([0,1,2,3], ['v3 path','night path','STOP box','face range'])
            ax.set_xlim(0,merged[-1]['t']);ax.set_title('Entire recorded lap')
        else:
            measured = [r for r in subset if r['range']]
            ax.scatter([r['t'] for r in measured],[r['forward_m'] for r in measured],s=7,color='#276897',label='valid sign-face returns')
            box_only = [r for r in subset if r['box'] and not r['range']]
            ax.scatter([r['t'] for r in box_only],[0]*len(box_only),s=4,color='#999',label='box only (no range)')
            ax.set(xlim=(67,77), ylabel='base forward distance (m)', xlabel='RGB capture time from start (s)',title='STOP approach, 67–77 s')
            ax.legend(loc='upper right',fontsize=8)
    fig.savefig(args.output/'stop_timeline.png',dpi=145)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['faces','scan','overlap'])
    parser.add_argument('--bag',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--paths',type=Path)
    parser.add_argument('--model',choices=['v3','night'],default='v3')
    parser.add_argument('--detections',type=Path)
    parser.add_argument('--config',type=Path,default=Path('src/sly_lane_following/config/e4_gem07.yaml'))
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    if args.action=='overlap':
        overlap(args)
        return
    volumes = list(args.bag.glob('*.db3'))
    if len(volumes)!=1:
        raise ValueError('Exactly one input volume expected')
    with sqlite3.connect(volumes[0].resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        images = topic_index(db,'/oak/rgb/image_raw')
        clouds = topic_index(db,'/ouster/points')
        if args.action=='faces':
            causal_faces(args,db,images,clouds)
        else:
            audit_scans(args,db,images,clouds,read_lines(args.paths/f'{args.model}.jsonl'))


if __name__=='__main__':
    main()
