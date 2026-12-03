"""Full-colour COCO inference for Milestone 4, independent of the lane network."""
from hashlib import sha256
from pathlib import Path

YOLO11N_SHA256 = "0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1"
MODEL_URL = "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt"


class StopYolo:
    def __init__(self, weights, device="cpu"):
        path = Path(weights).expanduser().resolve(strict=True)
        if sha256(path.read_bytes()).hexdigest() != YOLO11N_SHA256:
            raise ValueError(f"YOLO11n checkpoint differs from pinned official release: {path}")
        from ultralytics import YOLO
        self.model = YOLO(str(path), task="detect")
        self.device = device
        if self.model.names[0] != "person" or self.model.names[11] != "stop sign":
            raise ValueError("Model does not provide the expected COCO person/stop sign classes")

    def detect_batch(self, images):
        """Return one list per BGR uint8 image in original, distorted pixel coordinates."""
        results = self.model.predict(images, imgsz=640, conf=0.25, iou=0.7,
                                     classes=[0, 11], device=self.device,
                                     verbose=False, save=False, half=False)
        detections = []
        for result in results:
            objects = []
            for x1, y1, x2, y2, confidence, class_id in result.boxes.data.detach().cpu().tolist():
                objects.append({"class_name": result.names[int(class_id)],
                                "confidence": float(confidence), "xyxy": [x1, y1, x2, y2]})
            detections.append(objects)
        return detections

    def detect(self, bgr):
        return self.detect_batch([bgr])[0]


def road_user_image(bgr):
    """Lift shadows on very dark road images using the same transform at fit and inference."""
    import cv2
    import numpy as np
    lower = bgr[bgr.shape[0]//2::8,::8]
    if np.percentile(cv2.cvtColor(lower,cv2.COLOR_BGR2GRAY), 65) >= 24:
        return bgr
    lut = np.rint(255.*(np.arange(256)/255.)**.55).astype(np.uint8)
    return cv2.LUT(bgr,lut)


def box_overlap(a, b):
    intersection = max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(0., min(a[3], b[3]) - max(a[1], b[1]))
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / max(1e-9, area_a + area_b - intersection)


def fuse_road_users(original, secondary, threshold, coco_person_min):
    """Class-wise duplicate suppression, with COCO people supported independently of STOP."""
    cones = [dict(d) for d in secondary if d['class_name']=='traffic_cone' and d['confidence']>=threshold]
    people = [dict(d) for d in secondary if d['class_name']=='person' and d['confidence']>=threshold]
    for d in original:
        if d['class_name']!='person' or d['confidence']<coco_person_min:
            continue
        if any(box_overlap(d['xyxy'], cone['xyxy'])>=.30 for cone in cones):
            continue
        people.append(dict(d))
    accepted = []
    for candidates in (cones,people):
        selected = []
        for d in sorted(candidates,key=lambda item:-item['confidence']):
            if all(box_overlap(d['xyxy'], other['xyxy'])<.48 for other in selected):
                selected.append(d)
        accepted.extend(selected)
    return accepted


def fuse_contained_people(original, secondary, threshold, coco_min, person_min, cone_min):
    """Fuse one-to-one cross-model full-body / partial-body hypotheses at similar positions."""
    road = [obj for obj in secondary if obj["confidence"] >= (
        person_min if obj["class_name"] == "person" else cone_min)]
    pairs = []
    for i, candidate in enumerate(road):
        if candidate["class_name"] != "person":
            continue
        x, y, X, Y = candidate["xyxy"]
        area = (X-x)*(Y-y)
        for j, other in enumerate(original):
            if other["class_name"] != "person" or other["confidence"] < coco_min:
                continue
            a, b, A, B = other["xyxy"]
            intersection = max(0., min(X,A)-max(x,a))*max(0., min(Y,B)-max(y,b))
            containment = intersection/max(1., min(area, (A-a)*(B-b)))
            iou = box_overlap(candidate["xyxy"], other["xyxy"])
            centered = (abs(x+X-a-A)*.5 <= .40*max(X-x,A-a)
                        and abs(y+Y-b-B)*.5 <= .40*max(Y-y,B-b))
            if iou >= .30 and containment >= .85 and centered:
                pairs.append((iou, i, j))
    matched_road, matched_coco = set(), set()
    drop_road, drop_coco = set(), set()
    for _, i, j in sorted(pairs, reverse=True):
        if i in matched_road or j in matched_coco:
            continue
        matched_road.add(i)
        matched_coco.add(j)
        if original[j]["confidence"] >= road[i]["confidence"]:
            drop_road.add(i)
        else:
            drop_coco.add(j)
    kept_coco = [obj for j,obj in enumerate(original) if j not in drop_coco]
    kept_road = [obj for i,obj in enumerate(road) if i not in drop_road]
    return fuse_road_users(kept_coco, kept_road, threshold, coco_min)


def _roi_features(image,box,raw):
    import cv2
    import numpy as np
    x,y,X,Y=box;h,w=image.shape[:2];bw=max(X-x,2);bh=max(Y-y,2)
    feature=[np.log(bw/bh),np.log(bh/h),np.log(bw/w),x/w,(w-X)/w,y/h,(h-Y)/h,float(min(x,y,w-X,h-Y)<3)]
    # Relative extent of two independent networks. Low-score observations provide geometry only.
    for source in ('raw_coco','raw_road_yolo'):
        candidates=[o for o in raw[source] if o['class_name']=='person' and box_overlap(box,o['xyxy'])>=.27]
        candidate=max(candidates,key=lambda o:o['confidence'],default=None)
        if candidate is None: feature.extend([0.]*5);continue
        a,b,A,B=candidate['xyxy'];feature.extend([candidate['confidence'],np.clip((a-x)/bw,-1,1),np.clip((A-X)/bw,-1,1),np.clip((b-y)/bh,-1,1),np.clip((B-Y)/bh,-1,1)])
    # Regress width on current pixels: visualize reflectance, local brightness structure and lateral edges.
    rect=(max(0,round(x-.55*bw)),max(0,round(y)),min(w,round(X+.55*bw)),min(h,round(Y)))
    roi=image[rect[1]:rect[3],rect[0]:rect[2]]
    patch=cv2.resize(roi,(40,40),interpolation=cv2.INTER_AREA).astype(float)/255.
    level=float(np.quantile(patch,.65));normalized=(patch-level)/max(.06,float(np.quantile(patch,.9)-np.quantile(patch,.1)))
    reduced=cv2.resize(np.clip(normalized,-2.,2.),(8,5),interpolation=cv2.INTER_AREA)
    horizontal=cv2.resize(np.abs(np.diff(normalized,axis=1)),(8,5),interpolation=cv2.INTER_AREA)
    feature.extend([level]);return np.array(feature+list(reduced.flat)+list(np.minimum(2,horizontal).flat),float)

def refine_people(bgr, original, secondary, merged, regressor):
    """Estimate the visible horizontal person extent using current-frame ROI and raw box geometry."""
    import cv2
    import numpy as np
    if not any(o['class_name']=='person' for o in merged):
        return merged
    gray=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
    if np.percentile(gray[gray.shape[0]//2::8,::8],65)<24:
        gray=cv2.LUT(gray,np.uint8(np.rint(255*np.power(np.arange(256)/255.,.50))))
    means,std,W,strength=regressor
    raw={'raw_coco':original,'raw_road_yolo':secondary}
    result=[]
    for item in merged:
        if item['class_name']!='person':
            result.append(item)
            continue
        box=np.array(item['xyxy'],float)
        x,y,X,Y=box
        if min(X-x,Y-y)<2 or x>=gray.shape[1] or y>=gray.shape[0] or X<=0 or Y<=0:
            result.append(item)
            continue
        feature=np.r_[1.,np.clip((_roi_features(gray,box,raw)-means)/std,-6,6)]
        box[[0,2]]+=np.clip(feature@W,-.34,.34)*(X-x)*strength
        box[[0,2]]=np.clip(box[[0,2]],0,gray.shape[1])
        result.append(dict(item,xyxy=box.tolist()))
    return result

def load_roi_regressor(path, metadata):
    import numpy as np
    filename=metadata["roi_file"]
    if not filename or filename!=Path(filename).name:
        raise ValueError("Expected ROI calibration beside the main detector")
    roi=path.with_name(filename)
    if sha256(roi.read_bytes()).hexdigest()!=metadata["roi_sha256"]:
        raise ValueError("ROI regressor hash mismatch")
    with np.load(roi,allow_pickle=False) as bundle:
        means,std,W=(bundle[k].astype(float,copy=True) for k in ("means","std","W"))
    strength=float(metadata["roi_strength"])
    if (means.shape!=(99,) or std.shape!=means.shape or W.shape!=(100,2)
        or any(not np.isfinite(v).all() for v in (means,std,W))
        or min(std)<=0 or not 0.<strength<=1.):
        raise ValueError("Invalid ROI regressor parameters")
    return means,std,W,strength

class RoadUserYolo:
    """Two-class road-user detector paired with the unchanged official STOP detector."""
    def __init__(self, stop_weights, road_user_weights, device="cpu"):
        import json
        from ultralytics import YOLO

        self.stop = StopYolo(stop_weights, device)
        path = Path(road_user_weights).expanduser().resolve(strict=True)
        metadata_bytes = path.with_suffix(".json").read_bytes()
        metadata = json.loads(metadata_bytes)
        self.metadata_sha256 = sha256(metadata_bytes).hexdigest()
        expected = metadata["sha256"]
        if len(expected) != 64 or sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError("Road-user checkpoint hash mismatch")
        self.model = YOLO(str(path), task="detect")
        if self.model.names != {0: "person", 1: "traffic_cone"}:
            raise ValueError(f"Unexpected road-user detector labels: {self.model.names}")
        self.device = device
        self.threshold = float(metadata["confidence"])
        self.imgsz = int(metadata["imgsz"])
        self.dark_imgsz = int(metadata.get("dark_imgsz",self.imgsz))
        if metadata["preprocessing"] != "dark_rgb_gamma_v1":
            raise ValueError("Unsupported road-user RGB preprocessing version")
        self.sha256 = expected
        self.coco_person_min = metadata.get("coco_person_min")
        roi_version = metadata.get("roi_regression")
        if roi_version not in (None, "horizontal_rgb_v1"):
            raise ValueError(f"Unsupported ROI regression {roi_version}")
        self.roi_regressor = load_roi_regressor(path,metadata) if roi_version else None
        self.roi_version = roi_version
        self.roi_sha256 = metadata["roi_sha256"] if roi_version else None
        self.roi_file = metadata["roi_file"] if roi_version else None
        self.fusion = metadata.get("fusion", "class_nms")
        if self.fusion not in ("class_nms", "contained_person_v1"):
            raise ValueError(f"Unsupported road-user fusion {self.fusion}")
        if self.fusion == "contained_person_v1":
            self.person_confidence = float(metadata["person_confidence"])
            self.cone_confidence = float(metadata["cone_confidence"])
            if self.coco_person_min is None or not all(
                    self.threshold <= cut <= 1. for cut in (self.person_confidence,self.cone_confidence)):
                raise ValueError("Invalid per-class detection thresholds")

    def detect_with_candidates(self, bgr):
        return self.road_detections(bgr, self.stop.detect(bgr))

    def road_detections(self, bgr, original):
        processed = road_user_image(bgr)
        size = self.dark_imgsz if processed is not bgr else self.imgsz
        result = self.model.predict(processed, imgsz=size, conf=.05, iou=.7,
                                    classes=[0, 1], device=self.device, verbose=False, save=False)[0]
        secondary = []
        for x0, y0, x1, y1, score, cls in result.boxes.data.detach().cpu().tolist():
            secondary.append({"class_name": self.model.names[int(cls)], "confidence": float(score),
                              "xyxy": [x0, y0, x1, y1]})
        merged = [d for d in original if d["class_name"]=="stop sign"]
        if self.fusion == "contained_person_v1":
            merged.extend(fuse_contained_people(original, secondary, self.threshold,
                          float(self.coco_person_min), self.person_confidence, self.cone_confidence))
        elif self.coco_person_min is None:
            merged.extend(d for d in secondary if d["confidence"] >= self.threshold)
        else:
            merged.extend(fuse_road_users(original, secondary, self.threshold, float(self.coco_person_min)))
        if self.roi_regressor is not None:
            merged = refine_people(bgr,original,secondary,merged,self.roi_regressor)
        candidates = [dict(d, source="coco_yolo11n") for d in original]
        candidates.extend(dict(d, source="road_users_yolo11n") for d in secondary)
        return merged, candidates

    def detect(self, bgr):
        return self.detect_with_candidates(bgr)[0]
