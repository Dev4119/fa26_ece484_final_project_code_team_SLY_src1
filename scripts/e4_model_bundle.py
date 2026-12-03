#!/usr/bin/env python3
"""Pack the selected GEM07 object models and the exact auxiliary files their metadata requests."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import tarfile
import tempfile


def model_manifest(stop_weights, road_weights):
    """Compare expected artifacts on disk against the ready event from the ROS process."""
    from sly_lane_following.stop_yolo import YOLO11N_SHA256
    sidecar=road_weights.with_suffix('.json')
    raw=sidecar.read_bytes()
    metadata=json.loads(raw)
    files=dict(stop=stop_weights.name,road=road_weights.name,metadata=sidecar.name)
    expected=dict(stop_sha256=sha256(stop_weights.read_bytes()).hexdigest(),
                  road_user_sha256=sha256(road_weights.read_bytes()).hexdigest(),
                  road_user_metadata_sha256=sha256(raw).hexdigest(),
                  road_user_roi_version=metadata.get('roi_regression'),road_user_roi_sha256=None)
    if expected['stop_sha256']!=YOLO11N_SHA256 or expected['road_user_sha256']!=metadata['sha256']:
        raise ValueError('STOP or road-user weights differ from release SHA-256')
    if expected['road_user_roi_version'] is not None:
        filename=metadata['roi_file']
        if not filename or filename!=Path(filename).name:
            raise ValueError('Expected an ROI filename in the model directory')
        expected['road_user_roi_sha256']=sha256(road_weights.with_name(filename).read_bytes()).hexdigest()
        if expected['road_user_roi_sha256']!=metadata['roi_sha256']:
            raise ValueError('ROI artifact differs from release SHA-256')
        files['roi']=filename
    return dict(files=files,identity=expected)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    sys.path.insert(0,str(root/'src/sly_lane_following'))
    data=root/'results/milestone4_stop_sign/models'
    stop=Path(os.environ.get('SLY_STOP_WEIGHTS',data/'yolo11n.pt')).expanduser()
    road=Path(os.environ.get('SLY_ROAD_USER_WEIGHTS',data/'person_cone_best.pt')).expanduser()
    manifest=model_manifest(stop,road)
    files={'yolo11n.pt':stop,'person_cone_best.pt':road,
           'person_cone_best.json':road.with_suffix('.json')}
    roi=manifest['files'].get('roi')
    if roi:
        if roi in files:
            raise ValueError('ROI filename collides with a detector file')
        files[roi]=road.with_name(roi)
    dest=args.output.expanduser().absolute()
    with tempfile.NamedTemporaryFile(dir=dest.parent,prefix=dest.name+'.',delete=False) as tmp:
        temporary=Path(tmp.name)
    try:
        with tarfile.open(temporary,'w',dereference=True) as archive:
            for name,source in files.items():
                archive.add(source,arcname=name,recursive=False)
        temporary.replace(dest)
    finally:
        temporary.unlink(missing_ok=True)
    print(dest)
    print(*files,sep='\n')


if __name__=='__main__':
    main()
