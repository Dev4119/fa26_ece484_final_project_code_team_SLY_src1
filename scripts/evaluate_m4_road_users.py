"""Evaluate the fixed person/cone observer using reviewed boxes and an image-group split."""
import argparse
import json
from pathlib import Path



def overlap(a,b):
    area = max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return area/max(1e-9,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-area)


def calculate(records,threshold):
    counts = {}
    confusions=[]
    for rec in records:
        gts=rec["boxes"]
        preds=[p for p in rec["predictions"] if p["score"]>=threshold]
        for p in preds:
            if p["cls"] == 0 and any(g["cls"]==1 and overlap(p["xyxy"],g["xyxy"])>=.3 for g in gts):
                confusions.append(rec["uid"])
        for cls,name in enumerate(("person","traffic_cone")):
            matched=set()
            domain="sim" if rec["source"]=="gazebo" else "real"
            def increase(scope,key):
                for area in (domain,"combined"):
                    count=counts.setdefault((area,name,scope),{"tp":0,"fp":0,"fn":0})
                    count[key]+=1
            for p in sorted((v for v in preds if v["cls"]==cls),key=lambda v:-v["score"]):
                ious=[(overlap(g["xyxy"],p["xyxy"]),i) for i,g in enumerate(gts) if g["cls"]==cls and i not in matched]
                iou,index=max(ious,default=(0,None))
                if iou>=.5:
                    matched.add(index)
                    increase("all","tp")
                    increase(gts[index]["difficulty"],"tp")
                else:
                    increase("all","fp")
                    x,y,X,Y=p["xyxy"]
                    scope="small" if Y-y<24 else ("clipped" if min(x,y)<=1 or X>=rec["width"]-1 or Y>=rec["height"]-1 else "clear")
                    increase(scope,"fp")
            for i,g in enumerate(gts):
                if g["cls"]==cls and i not in matched:
                    increase("all","fn")
                    increase(g["difficulty"],"fn")
    out={}
    for (domain,name,scope),n in counts.items():
        tp,fp,fn=(n[k] for k in ("tp","fp","fn"))
        out.setdefault(domain,{}).setdefault(name,{})[scope]=dict(n,precision=tp/(tp+fp) if tp+fp else None,recall=tp/(tp+fn) if tp+fn else None)
    return {"metrics":out, "cone_as_person_iou03_images":sorted(set(confusions))}


def main():
    import cv2
    from ultralytics import YOLO
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset",type=Path)
    parser.add_argument("weights",type=Path)
    parser.add_argument("out",type=Path)
    parser.add_argument("--split",choices=("train","val","test"),required=True)
    parser.add_argument("--size",type=int,default=640)
    parser.add_argument("--dark-size",type=int)
    parser.add_argument("--thresholds",type=float,nargs="+",default=[.25])
    parser.add_argument("--device",default="0")
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    records=[r for r in json.loads((args.dataset/'manifest.json').read_text()) if r["split"]==args.split]
    model=YOLO(str(args.weights))
    from sly_lane_following.stop_yolo import road_user_image
    for r in records:
        original=cv2.imread(r["source_image"])
        processed=road_user_image(original)
        size=args.dark_size if args.dark_size and processed is not original else args.size
        data=model.predict(processed,imgsz=size,conf=.05,iou=.7,device=args.device,verbose=False)[0]
        r["predictions"]=[dict(cls=int(c),score=float(s),xyxy=[x,y,X,Y]) for x,y,X,Y,s,c in data.boxes.data.cpu().tolist()]
    (args.out/f"{args.split}_raw.jsonl").write_text("".join(json.dumps(r)+"\n" for r in records))
    scores={str(q):calculate(records,q) for q in args.thresholds}
    (args.out/f"{args.split}_score.json").write_text(json.dumps(scores,indent=2)+"\n")
    for q,stats in scores.items():
        summary={d:{k:{m:round(v,3) if v is not None else v for m,v in data.get("clear",{}).items() if m in ("precision","recall")} for k,data in cls.items()} for d,cls in stats["metrics"].items()}
        print(q,summary,"cone_as_person",len(stats["cone_as_person_iou03_images"]))


if __name__=="__main__":
    main()
