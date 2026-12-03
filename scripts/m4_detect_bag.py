#!/usr/bin/env python3
"""Read original OAK RGB images; make a blind contact review or run pinned YOLO11n."""
import argparse
import json
from pathlib import Path
import sqlite3
import time
import yaml

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image


def images(bag, indices=None, recovery=None):
    """Open source SQLite volumes immutable; this project uses one volume per bag."""
    files = list(bag.glob("*.db3"))
    if len(files) != 1:
        raise ValueError(f"Expected exactly one SQLite volume in {bag}")
    db = sqlite3.connect(files[0].resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    try:
        topic = db.execute("select id from topics where name='/oak/rgb/image_raw' and type='sensor_msgs/msg/Image'").fetchone()
        if topic is None:
            raise ValueError(f"RGB topic missing in {bag}")
        if recovery is None:
            identifiers = db.execute("select id from messages where topic_id=? order by timestamp,id", topic).fetchall()
        else:
            meta = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
            recovery["expected_rgb"] = next(t["message_count"] for t in meta["topics_with_message_count"]
                                            if t["topic_metadata"]["name"] == "/oak/rgb/image_raw")
            recovery["unreadable_message_ids_all_topics"] = []
            recovery["unreadable_rgb_ids"] = []
            recovery["mode"] = "immutable SQLite by rowid; frame denotes readable RGB index, not original global frame number"
            readable = []
            # rosbag2 assigns rowids consecutively starting at 1. Damaged b-tree pages
            # can invalidate an ordered scan, while other rowids are independently readable.
            for message_id in range(1, meta["message_count"]+1):
                try:
                    row = db.execute("select topic_id,timestamp from messages where id=?", (message_id,)).fetchone()
                except sqlite3.DatabaseError:
                    recovery["unreadable_message_ids_all_topics"].append(message_id)
                    continue
                if row and row[0] == topic[0]:
                    readable.append((row[1],message_id))
            identifiers = [(message_id,) for _,message_id in sorted(readable)]
            recovery["reachable_rgb"] = len(identifiers)
        bridge = CvBridge()
        first = None
        for i, (identifier,) in enumerate(identifiers):
            if indices is not None and i and i not in indices:
                continue
            try:
                data, = db.execute("select data from messages where id=?", (identifier,)).fetchone()
                # Refuse obviously incomplete/corrupt CDR before handing it to ROS.
                # These bags originally carry 768x480 uncompressed BGR8.
                if recovery is not None and (len(data) < 768*480*3 or b"oak_rgb_camera_optical_frame" not in data[:180]):
                    raise ValueError("invalid RGB payload")
                msg = deserialize_message(data, Image)
                if len(msg.data) != int(msg.height)*msg.step:
                    raise ValueError("invalid RGB layout")
                image = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            except (sqlite3.DatabaseError, RuntimeError, ValueError) as e:
                if recovery is None:
                    raise
                recovery["unreadable_rgb_ids"].append([identifier,str(e)])
                continue
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if first is None:
                first = stamp
            if indices is not None and i not in indices:
                continue
            yield i, stamp, (stamp-first)*1e-9, image
    finally:
        db.close()


def save_sheet(samples, path):
    cols = 5
    w, h = samples[0].shape[1], samples[0].shape[0]
    page = np.zeros((((len(samples)+cols-1)//cols)*h, w*cols, 3), dtype=np.uint8)
    for i, sample in enumerate(samples):
        y, x = divmod(i, cols)
        page[y*h:(y+1)*h, x*w:(x+1)*w] = sample
    if not cv2.imwrite(str(path), page):
        raise IOError(path)


def contacts(args):
    selected = set(range(args.first,args.last+1,args.stride))
    pending = []
    page = 0
    for i, stamp, t, image in images(args.bag, selected, {} if args.recover else None):
        view = cv2.resize(image, (args.width, round(image.shape[0]*args.width/image.shape[1])))
        view = cv2.copyMakeBorder(view, 0, 22, 0, 0, cv2.BORDER_CONSTANT)
        cv2.putText(view, f"{i}   {t:.3f}s", (2, view.shape[0]-5), cv2.FONT_HERSHEY_SIMPLEX, .48, (255,255,255), 1, cv2.LINE_AA)
        pending.append(view)
        if len(pending)==25:
            save_sheet(pending, args.output/f"contact_{page:02d}.jpg")
            pending.clear()
            page += 1
    if pending:
        save_sheet(pending,args.output/f"contact_{page:02d}.jpg")


def evidence(args):
    """Export raw and marked frames at reviewer-selected frame indices."""
    selected = set(args.frames or range(args.first, args.last+1, args.stride))
    detected = {r["frame"]:r for r in
                (json.loads(line) for line in args.detections.open())} if args.detections else {}
    thumbs = []
    for i, stamp, t, image in images(args.bag, selected, {} if args.recover else None):
        if args.roi:
            x1,y1,x2,y2=args.roi
            thumb=cv2.resize(image[y1:y2,x1:x2],(args.width,round(args.width*(y2-y1)/(x2-x1))))
        else:
            if not cv2.imwrite(str(args.output/f"{i:04d}_raw.jpg"),image):
                raise IOError(args.output)
            marked=image.copy()
            for d in detected.get(i,{}).get("detections", []):
                x1,y1,x2,y2 = np.round(d["xyxy"]).astype(int)
                colour = (0,210,255) if d["class_name"]=="stop sign" else (0,225,120)
                cv2.rectangle(marked,(x1,y1),(x2,y2),colour,2)
                cv2.putText(marked,f"{d['class_name']} {d['confidence']:.2f}",(max(0,x1-40),max(18,y1-5)),
                            cv2.FONT_HERSHEY_SIMPLEX,.48,colour,1,cv2.LINE_AA)
            if not cv2.imwrite(str(args.output/f"{i:04d}_detections.jpg"),marked):
                raise IOError(args.output)
            thumb=cv2.resize(marked,(args.width,round(args.width*image.shape[0]/image.shape[1])))
        thumb=cv2.copyMakeBorder(thumb,0,24,0,0,cv2.BORDER_CONSTANT)
        cv2.putText(thumb,f"frame {i}  {t:.3f}s",(2,thumb.shape[0]-5),
                    cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
        thumbs.append(thumb)
    if thumbs:
        save_sheet(thumbs,args.output/"summary.jpg")


def detect(args):
    import torch
    import ultralytics
    from sly_lane_following.stop_yolo import StopYolo, MODEL_URL, YOLO11N_SHA256
    detector = StopYolo(args.weights,args.device)
    count = 0
    pending = []
    elapsed_predict = []
    def flush(rows, out):
        nonlocal count
        start = time.perf_counter()
        detections = detector.detect_batch([r[3] for r in rows])
        elapsed_predict.append((len(rows),(time.perf_counter()-start)*1000))
        for (i,ns,t,_), ds in zip(rows,detections,strict=True):
            out.write(json.dumps(dict(frame=i,stamp_ns=ns,t_s=t,detections=ds),allow_nan=False)+"\n")
        out.flush()
        count += len(rows)
        if count % 512 == 0:
            print(f"{args.bag.name}: {count}",flush=True)
    recovery = {} if args.recover else None
    begin = time.perf_counter()
    with (args.output/"detections.jsonl").open("w") as out:
        for row in images(args.bag,recovery=recovery):
            pending.append(row)
            if len(pending)==args.batch:
                flush(pending,out)
                pending.clear()
        if pending:
            flush(pending,out)
    summary = dict(frames=count, elapsed_wall_s=time.perf_counter()-begin,
                   model_url=MODEL_URL, weight_sha256=YOLO11N_SHA256, ultralytics=ultralytics.__version__,
                   torch=torch.__version__, device=args.device, gpu=torch.cuda.get_device_name() if torch.cuda.is_available() else None,
                   conf=.25,iou=.7,imgsz=640,classes={"0":"person","11":"stop sign"}, batch=args.batch,
                   source_colour="original distorted BGR8", first_batch_ms=elapsed_predict[0][1],
                   median_batch_ms=float(np.median([p[1] for p in elapsed_predict[1:]])) if len(elapsed_predict)>1 else None)
    if recovery is not None:
        (args.output/"recovery.json").write_text(json.dumps(recovery,indent=2)+"\n")
    (args.output/"inference.json").write_text(json.dumps(summary,indent=2)+"\n")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("contacts","detect","evidence"))
    p.add_argument("bag",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--detections",type=Path)
    p.add_argument("--frames",type=int,nargs="+")
    p.add_argument("--roi",type=int,nargs=4,metavar=("X1","Y1","X2","Y2"))
    p.add_argument("--recover",action="store_true",help="Read intact rows of a malformed SQLite bag and log recovery coverage")
    p.add_argument("--weights",type=Path)
    p.add_argument("--device",default="0")
    p.add_argument("--batch",type=int,default=8)
    p.add_argument("--stride",type=int,default=30)
    p.add_argument("--first",type=int,default=0)
    p.add_argument("--last",type=int,default=5000)
    p.add_argument("--width",type=int,default=260)
    args=p.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    {"contacts":contacts,"detect":detect,"evidence":evidence}[args.action](args)


if __name__=="__main__":
    main()
