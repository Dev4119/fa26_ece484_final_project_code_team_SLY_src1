"""Score stop-sign visibility intervals against offline RGB detections."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median

# Hand review of full-scene contact sheets and original-resolution entry/exit frames.
# Frame numbers are zero-based within each readable bag. The back of the sign
# is a real object, but a detection there must not create a route stop.
INTERVALS = {
    "oak_front_image": [
        ("distant_turn", "front", 926, 1167),
        ("frontal_approach", "front", 1741, 2609),
        ("opposing_back", "irrelevant_face", 3375, 3705),
    ],
    "run_20261118_200350": [("night_frontal", "front", 0, 2416)],
    "run_20261118_200841": [],
}


def iou(a, b):
    w = max(0., min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0., min(a[3], b[3]) - max(a[1], b[1]))
    inter = w * h
    denom = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - inter
    return inter / denom if denom > 0. else 0.


def stop_boxes(row):
    return [d["xyxy"] for d in row["detections"] if d["class_name"] == "stop sign"]


def measure(subset):
    dt = median(b["t_s"]-a["t_s"] for a,b in zip(subset,subset[1:]))
    stable = first = gap_start = None
    previous_boxes = []
    previous_t = None
    times = []
    gaps = []
    for row in subset:
        t = row["t_s"]
        boxes = stop_boxes(row)
        if boxes:
            times.append(t)
            if first is None:
                first = row
            if gap_start is not None:
                gaps.append((gap_start,t))
                gap_start = None
        elif gap_start is None:
            gap_start = t
        lengths = []
        for b in boxes:
            prior = max((length for prev,length in previous_boxes if iou(b, prev)>=.3), default=0)
            lengths.append(1 + (prior if previous_t is not None and 0<t-previous_t<=.075 else 0))
        if stable is None and any(n>=3 for n in lengths):
            stable = row
        previous_t = t
        previous_boxes = list(zip(boxes,lengths))
    if gap_start is not None:
        gaps.append((gap_start,subset[-1]["t_s"]+dt))
    return dict(start_s=subset[0]["t_s"],end_s=subset[-1]["t_s"],readable=len(subset),positive=len(times),
                first_detection_s=first["t_s"] if first else None,
                stable_at_s=stable["t_s"] if stable else None,
                stable_delay_s=stable["t_s"]-subset[0]["t_s"] if stable else None,
                first_width_px=stop_boxes(first)[0][2]-stop_boxes(first)[0][0] if first else None,
                max_without_box_s=max((end-begin for begin,end in gaps),default=0.),
                max_without_box_after_stable_s=max((end-begin for begin,end in gaps if begin>stable["t_s"]), default=0.) if stable else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    events, totals = [], {}
    for bag_name, intervals in INTERVALS.items():
        rows = [json.loads(l) for l in (args.root/bag_name/"detections.jsonl").read_text().splitlines()]
        totals[bag_name] = dict(rgb=len(rows),duration_s=rows[-1]["t_s"]-rows[0]["t_s"],
                                positive_by_class={cls:sum(any(d["class_name"]==cls for d in row["detections"]) for row in rows)
                                                   for cls in ("person","stop sign")},
                                unexpected_stop_frames=sum(bool(stop_boxes(r)) and not any(lo<=r["frame"]<=hi for _,_,lo,hi in intervals) for r in rows))
        for name, role, lo, hi in intervals:
            subset = [r for r in rows if lo<=r["frame"]<=hi]
            events.append(dict(bag=bag_name, encounter=name, role=role, start_frame=lo, end_frame=hi, **measure(subset)))
    with (args.root/"recognition_events.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=events[0])
        writer.writeheader()
        writer.writerows(events)
    result = dict(stability="3 consecutive RGB observations; adjacent box IoU >= 0.3; per-frame dt <= 75 ms",
                  observation_only=True, bags=totals, events=events)
    (args.root/"recognition_summary.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__ == "__main__":
    main()
