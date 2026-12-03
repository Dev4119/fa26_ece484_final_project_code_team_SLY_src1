#!/usr/bin/env python3
"""Score frozen clean segmentation labels and inspect night-bag first-loss windows."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sqlite3
import time

import cv2
import numpy as np
import yaml


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stats(pred, label, mask):
    return np.array([np.count_nonzero(pred & (label == 1) & mask),
                     np.count_nonzero(pred & (label == 0) & mask),
                     np.count_nonzero(~pred & (label == 1) & mask)], dtype=np.int64)


def scores(counts):
    tp, fp, fn = map(int, counts)
    return dict(tp=tp, fp=fp, fn=fn, precision=tp/max(1,tp+fp),
                recall=tp/max(1,tp+fn), iou=tp/max(1,tp+fp+fn))


def segmentation(project, out):
    from sly_lane_following.neural import NeuralMask
    dataset = project/'results/night_v1/dataset'
    manifest = dataset/'manifest.json'
    frames = [f for f in json.loads(manifest.read_text())['frames'] if f['split'] == 'evaluation']
    if len(frames) != 75 or len({f['stamp_ns'] for f in frames}) != 75:
        raise ValueError('Expected 75 unique labeled evaluation frames')
    # Score the exact same stored, undistorted images for both deployment weights.
    weights = {'v3':'enet_v3.pth', 'night':'enet_night_expanded.pth'}
    result = dict(manifest_sha256=digest(manifest), counts={}, models={}, reviewed_labels=75,
                  scope='Grouped evaluation split of the same dusk capture; v3 historical training overlaps the new split.',
                  near_region='original image y >= 360 px', ignore_label=255)
    rows = []
    archived = json.loads((project/'results/night_v1/evaluation/metrics.json').read_text())
    for name, weight in weights.items():
        path = project/'models'/weight
        inference = NeuralMask(path, 'cuda')
        result['models'][name] = {'weight':weight, 'sha256':digest(path)}
        totals = {k:np.zeros(3, dtype=np.int64) for k in ('all','near','far')}
        for f in frames:
            rgb, lab = (dataset/f[k] for k in ('image', 'label'))
            if digest(rgb) != f['image_sha256'] or digest(lab) != f['label_sha256']:
                raise ValueError(f"Image or label hash mismatch for {f['id']}")
            im, label = cv2.imread(str(rgb)), cv2.imread(str(lab), 0)
            pred = inference(im) > 0
            yy = np.arange(label.shape[0])[:,None]
            row = dict(model=name, frame=f['index'], stamp_ns=f['stamp_ns'])
            for key, mask in [('all', label!=255), ('near', (label!=255)&(yy>=360)),
                              ('far', (label!=255)&(yy>=275)&(yy<360))]:
                c = stats(pred,label,mask)
                row[key] = scores(c)
                totals[key] += c
            rows.append(row)
        result['counts'][name] = {k:scores(c) for k,c in totals.items()}
        old = archived['expanded' if name=='night' else name]['clean']
        result['models'][name]['historical_pixel_count_deltas'] = {
            k:{m:int(result['counts'][name][k][m]-old[k][m]) for m in ('tp','fp','fn')} for k in totals}
        del inference
    (out/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
    (out/'per_frame.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))


def recorded_pairs(bag, end):
    """Recover rows in arrival order until end of window; exact stamped pairing.

    Both evening databases have damage. A gap is recorded and never filled.
    Keep the original Image messages and CameraInfo from the exact same exposure.
    """
    from sensor_msgs.msg import CameraInfo, Image
    from rclpy.serialization import deserialize_message
    from sly_lane_following.node import stamp_ns
    db_path, = bag.glob('*.db3')
    db = sqlite3.connect(db_path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    rgb, = db.execute("select id from topics where name='/oak/rgb/image_raw'").fetchone()
    info, = db.execute("select id from topics where name='/oak/rgb/camera_info'").fetchone()
    count = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']['message_count']
    stats_ = Counter()
    infos, image_queue = {}, {}
    t0 = None
    try:
        for rowid in range(1,count+1):
            try:
                row = db.execute('select topic_id from messages where id=?',(rowid,)).fetchone()
                if not row or row[0] not in (info,rgb):
                    continue
                topic = row[0]
                data, = db.execute('select data from messages where id=?',(rowid,)).fetchone()
                if b'oak_rgb_camera_optical_frame' not in data[:180]:
                    raise ValueError('invalid CDR header')
                if topic == rgb and len(data) < 768*480*3:
                    raise ValueError('incomplete RGB payload')
                msg = deserialize_message(data,Image if topic==rgb else CameraInfo)
            except (sqlite3.DatabaseError,RuntimeError,ValueError):
                stats_['unreadable_rows_or_payloads_in_prefix'] += 1
                continue
            stamp = stamp_ns(msg.header)
            if topic == rgb:
                if t0 is None:
                    t0 = stamp
                image_queue[stamp] = msg
            else:
                infos[stamp] = msg
            if t0 is not None and (stamp-t0)*1e-9 > end+.25:
                break
            if stamp in infos and stamp in image_queue:
                image = image_queue.pop(stamp)
                ci = infos.pop(stamp)
                yield stamp, (stamp-t0)*1e-9, image, ci, stats_
        stats_['unpaired_images_including_read_ahead'] = len(image_queue)
    finally:
        db.close()


def night_window(bag, expected, project, out):
    import rclpy
    from rclpy.time import Time
    from sly_lane_following.node import LaneNode
    cfg = project/'src/sly_lane_following/config'
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','reliable_input:=false',
                     '-p',f'config:={cfg}/real_enet_night.yaml',
                     '-p',f'control_config:={cfg}/e4_pure_pursuit.yaml'])
    node = LaneNode()
    rows, images = [], []
    previous_valid = False
    previous_t = None
    first_loss = None
    captured = []
    node.publish = lambda result, header, debug=None: captured.append((result,debug))
    counters = {}
    try:
        for stamp, t, image, ci, counters in recorded_pairs(bag,expected+.4):
            if t > expected+.4:
                break
            if previous_t is not None and t <= previous_t:
                raise ValueError('Out-of-order complete image pairs in evaluation prefix')
            previous_t = t
            node.get_clock().set_ros_time_override(Time(nanoseconds=stamp))
            node.on_info(ci)
            node.on_image(image)
            node.tick()
            r, debug = captured.pop()
            ctrl = r.get('control',{})
            valid = bool(ctrl.get('valid'))
            row = dict(t=t,stamp_ns=stamp, valid=valid,reason=ctrl.get('reason',r['reason']),
                       vision=r['reason'], selected=r.get('selected',[]), cand=[c['id'] for c in r.get('candidates',[])],
                       mode=ctrl.get('observation_mode'),speed=ctrl.get('speed',0.),steering=ctrl.get('steering_angle',0.))
            if previous_valid and not valid and first_loss is None:
                first_loss = row
            previous_valid = valid
            rows.append(row)
            if abs(t-expected) < .055 and debug is not None and len(images)<3:
                panel = cv2.resize(debug,(576,360))
                panel = cv2.copyMakeBorder(panel,0,32,0,0, cv2.BORDER_CONSTANT)
                cv2.putText(panel,f'{bag.name[-6:]}   {t:.4f} s   {row["reason"]}',(6,382),0,.52,(255,255,255),1,cv2.LINE_AA)
                images.append(panel)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if images:
        cv2.imwrite(str(out/(bag.name+'.jpg')),np.hstack(images))
    window = [row for row in rows if row['t'] >= expected-.4]
    (out/(bag.name+'.jsonl')).write_text(''.join(json.dumps(row)+'\n' for row in window))
    return dict(bag=bag.name, model='night', paired_frames_warmed_from_start=len(rows),
                prefix_valid_frames=sum(r['valid'] for r in rows), first_valid=next((r for r in rows if r['valid']),None),
                first_valid_to_invalid=first_loss, last_source_s=previous_t, rows_read_status=dict(counters),
                measured_window_s=[expected-.4,expected+.4])


def wire_probe(project, bag, out):
    """Verify a real stamp reaches both ROS outputs, using an isolated ROS domain."""
    import rclpy
    from rclpy.time import Time
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from diagnostic_msgs.msg import DiagnosticArray
    from ackermann_msgs.msg import AckermannDriveStamped
    from sensor_msgs.msg import CameraInfo, Image
    from sly_lane_following.node import LaneNode, stamp_ns

    cfg = project/'src/sly_lane_following/config'
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','footprint_diagnostics:=true',
                     '-p',f'config:={cfg}/real_enet.yaml','-p',f'control_config:={cfg}/e4_pure_pursuit.yaml'])
    lane = LaneNode()
    observer = Node('footprint_wire_probe')
    diag, requests = [], []
    observer.create_subscription(DiagnosticArray,'/sly/lane/footprint_status',diag.append,5)
    observer.create_subscription(AckermannDriveStamped,'/sly/control/request',requests.append,5)
    db_path, = bag.glob('*.db3')
    db = sqlite3.connect(db_path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    try:
        deadline=time.monotonic()+8
        while min(lane.footprint_pub.get_subscription_count(),lane.request_pub.get_subscription_count()) == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError('DDS endpoints did not match')
            rclpy.spin_once(observer,timeout_sec=.05)
        def payloads(topic):
            return db.execute('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? '
                              'ORDER BY m.timestamp,m.id LIMIT 10',(topic,))
        image = deserialize_message(next(iter(payloads('/oak/rgb/image_raw')))[0], Image)
        ns = stamp_ns(image.header)
        ci = next(x for x in (deserialize_message(v, CameraInfo) for v, in payloads('/oak/rgb/camera_info'))
                  if stamp_ns(x.header)==ns)
        lane.get_clock().set_ros_time_override(Time(nanoseconds=ns))
        lane.on_info(ci)
        lane.on_image(image)
        lane.tick()
        while not (diag and requests) and time.monotonic() < deadline:
            rclpy.spin_once(observer, timeout_sec=.05)
        assert len(diag)==len(requests)==1
        assert stamp_ns(diag[0].header)==stamp_ns(requests[0].header)==ns
        d=json.loads(diag[0].status[0].values[0].value)
        assert d == lane.last_footprint
        (out/'ros_topic_probe.json').write_text(json.dumps(dict(stamp_ns=ns, request_topic='/sly/control/request',
            speed=requests[0].drive.speed, diagnostic_topic='/sly/lane/footprint_status',
            diagnostic=d), indent=2)+'\n')
    finally:
        db.close()
        observer.destroy_node()
        lane.destroy_node()
        rclpy.try_shutdown()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['night','segmentation','wire'])
    parser.add_argument('--project',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--bag-root',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    cv2.setNumThreads(1)
    if args.action=='segmentation':
        segmentation(args.project, args.output)
    elif args.action=='wire':
        if not args.bag_root:
            parser.error('--bag-root must point to the dusk bag')
        wire_probe(args.project,args.bag_root,args.output)
    else:
        if not args.bag_root:
            parser.error('--bag-root is required for night')
        report=[night_window(args.bag_root/name,t,args.project,args.output) for name,t in
                [('run_20261118_200350',15.0667),('run_20261118_200841',23.3)]]
        (args.output/'night_windows.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main()
