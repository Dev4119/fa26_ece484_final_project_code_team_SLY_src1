"""Project time-tagged LiDAR returns into raw RGB and associate a stop-sign face.

Distances are reported in vehicle base_link, x forward and y left. Sensor
mounts are nominal model geometry; the returned quality flags are not a
calibration certificate. Never use a background cluster as a default range.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


def stamp_ns(msg):
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _joint(xyz, rpy):
    roll, pitch, yaw = rpy
    sr, sp, sy = np.sin(rpy)
    cr, cp, cy = np.cos(rpy)
    transform = np.eye(4)
    transform[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    transform[:3, 3] = xyz
    return transform


# Transcribe joint chains rather than guessing the axes from frame names.
# e4: gem_e4.urdf.xacro top_rack_joint/OS1_64, OS1-64 lidar_link_joint.
# sim: gem.urdf.xacro top_rack_joint / velodyne_joint / stereo_camera_joint.
_MOUNTS = {
    'e4': (
        'os_lidar', 'oak_rgb_camera_optical_frame',
        _joint([-.17,0,1.66], [1.5708,0,0])
        @ _joint([.02,.42,0], [1.5708,0,3.1416])
        @ _joint([0,0,.03618], [0,0,0]),
        np.array([.535, 0., 1.683]),
    ),
    'sim': (
        'velodyne_link', 'stereo_camera_link',
        _joint([-.10172,.6575,1.3921], [1.5708,0,3.1416])
        @ _joint([.02,.15,-.6575], [1.5708,0,3.1416]),
        np.array([.394, 0., 1.19]),
    ),
}


def _points(msg):
    formats = {2:'u1', 4:'u2', 6:'u4', 7:'f4', 8:'f8'}
    selected = [f for f in msg.fields if f.name in ('x','y','z','t','ring','reflectivity')]
    if not {'x','y','z'}.issubset({f.name for f in selected}):
        raise ValueError('CLOUD_FIELDS_MISSING')
    order = '>' if msg.is_bigendian else '<'
    dtype = np.dtype(dict(names=[f.name for f in selected],
                          formats=[order + formats[f.datatype] for f in selected],
                          offsets=[f.offset for f in selected], itemsize=msg.point_step))
    if msg.row_step < msg.width * msg.point_step or len(msg.data) < msg.row_step * msg.height:
        raise ValueError('CLOUD_LAYOUT_INVALID')
    fields = np.ndarray((msg.height,msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step,msg.point_step)).reshape(-1)
    xyz = np.column_stack([fields[key] for key in ('x','y','z')])
    return xyz, fields


@dataclass
class ProjectedCloud:
    uv: np.ndarray
    base_xyz: np.ndarray
    depth: np.ndarray
    offset_ns: np.ndarray
    scan_stamp_ns: int
    focal: tuple
    reflectivity: np.ndarray | None
    # Vehicle-coordinate XYZ of finite, in-range returns before image cropping.
    # This array does not imply observed free space between sparse beams.
    all_base_xyz: np.ndarray


def project_cloud(msg, camera_info, platform='e4'):
    cloud_frame, camera_frame, to_base, camera_position = _MOUNTS[platform]
    if msg.header.frame_id.lstrip('/') != cloud_frame:
        raise ValueError('CLOUD_FRAME_MISMATCH')
    if camera_info.header.frame_id.lstrip('/') != camera_frame:
        raise ValueError('CAMERA_FRAME_MISMATCH')
    k = np.array(camera_info.k, dtype=np.float64).reshape(3,3)
    d = np.array(camera_info.d, dtype=np.float64)
    if not np.isfinite(k).all() or min(k[0,0], k[1,1]) <= 0:
        raise ValueError('CAMERA_INTRINSICS_INVALID')
    if d.size and (not np.isfinite(d).all() or camera_info.distortion_model not in
                   ('plumb_bob','rational_polynomial','')):
        raise ValueError('CAMERA_DISTORTION_UNSUPPORTED')
    xyz, fields = _points(msg)
    valid = np.isfinite(xyz).all(axis=1) & (np.max(np.abs(xyz), axis=1)>0.01)
    ids = np.flatnonzero(valid)
    base = xyz[ids] @ to_base[:3,:3].T.astype(np.float32) + to_base[:3,3].astype(np.float32)
    all_base = base
    rel = base - camera_position.astype(np.float32)
    front = (rel[:,0] > .15) & (np.abs(rel[:,1]) < 1.8 * rel[:,0]) & (np.abs(rel[:,2]) < rel[:,0])
    ids = ids[front]
    rel = rel[front]
    base = base[front]
    optical = np.column_stack((-rel[:,1],-rel[:,2],rel[:,0]))
    if len(optical) and np.any(d):
        uv = cv2.projectPoints(optical, np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    else:
        uv = optical[:,:2] / optical[:,2:] * [k[0,0], k[1,1]] + k[:2,2]
    inside = (uv[:,0]>=0)&(uv[:,0]<camera_info.width)&(uv[:,1]>=0)&(uv[:,1]<camera_info.height)
    ids = ids[inside]
    offsets = fields['t'][ids].astype(np.int64) if 't' in fields.dtype.names else np.zeros(len(ids),np.int64)
    refl = fields['reflectivity'][ids] if 'reflectivity' in fields.dtype.names else None
    return ProjectedCloud(uv[inside], base[inside], optical[inside,2], offsets, stamp_ns(msg),
                          (float(k[0,0]),float(k[1,1])),refl,all_base)


def red_fraction(bgr, xyxy):
    """Quality cue for the painted front of this red octagonal portable sign."""
    h,w=bgr.shape[:2]
    x0,y0,x1,y1=map(float,xyxy)
    inset=.15
    xmin,xmax=np.clip(np.rint([x0+inset*(x1-x0),x1-inset*(x1-x0)]).astype(int),0,w)
    ymin,ymax=np.clip(np.rint([y0+inset*(y1-y0),y1-inset*(y1-y0)]).astype(int),0,h)
    if xmax<=xmin or ymax<=ymin:
        return 0.
    blue,green,red=cv2.split(bgr[ymin:ymax,xmin:xmax].astype(np.float32))
    colored=(red>=25)&(red>=1.32*green+4)&(red>=1.22*blue+4)
    return float(np.mean(colored))


def select_face(cloud, xyxy, image_stamp_ns, max_time_delta_s=.065, *, bgr=None):
    """Cluster inside an inset sign box; reject a continuous surface through its rim."""
    x0,y0,x1,y1 = map(float,xyxy)
    w,h = x1-x0,y1-y0
    empty = np.empty(0,dtype=int)
    face_red_fraction=None
    def invalid(reason, **data):
        return dict(valid=False,reason=reason,forward_m=None,lateral_m=None,
                    optical_depth_m=None,point_age_ms=None,support=0,face_red_fraction=face_red_fraction,**data), empty
    if min(w,h) < 4 or not all(map(math.isfinite,xyxy)):
        return invalid('BOX_TOO_SMALL')
    if bgr is None:
        return invalid('FACE_IMAGE_MISSING')
    face_red_fraction=red_fraction(bgr,xyxy)
    if face_red_fraction < .16:
        return invalid('FACE_COLOR_UNCONFIRMED')
    offsets = (cloud.uv - [(x1+x0)/2,(y1+y0)/2]) / [w,h]
    ax = np.abs(offsets)
    core = (ax.max(axis=1)<=.39)&(ax.sum(axis=1)<=.61)
    indices = np.flatnonzero(core)
    if not len(indices):
        return invalid('NO_FACE_POINTS')
    dt = (cloud.scan_stamp_ns - int(image_stamp_ns) + cloud.offset_ns) * 1e-6
    indices = indices[np.abs(dt[indices])<=1000*max_time_delta_s]
    if not len(indices):
        return invalid('POINT_TIME_STALE')
    order = indices[np.argsort(cloud.depth[indices])]
    gaps = np.diff(cloud.depth[order]) > np.maximum(.16,.018 * cloud.depth[order[:-1]])
    groups = np.split(order,np.flatnonzero(gaps)+1)
    ring = (ax[:,0]<=.80)&(ax[:,1]<=.75)&((ax[:,0]>.56)|(ax[:,1]>.56))
    options=[]
    rejected=[]
    for group in groups:
        if len(group)<3:
            continue
        # The actual portable sign has retroreflective sheeting. The calibrated
        # Ouster reflectivity scale reserves >100 for retroreflectors. In the
        # recorded e4 approach, diffuse surfaces behind the tiny distant plate
        # otherwise form credible-looking clusters. Missing a reflective face
        # gives unknown range. Gazebo does not model Ouster reflectivity.
        if cloud.reflectivity is not None and np.count_nonzero(cloud.reflectivity[group] > 100) < max(3,.4*len(group)):
            rejected.append('RETROREFLECTIVE_FACE_UNSUPPORTED')
            continue
        depth=float(np.median(cloud.depth[group]))
        physical_width=w*depth/cloud.focal[0]
        spread=np.ptp(offsets[group],axis=0)
        if not .12 <= physical_width <= 1.65 or spread[0]<.18:
            rejected.append('GEOMETRY_UNSUPPORTED')
            continue
        thickness=max(.12,.018*depth)
        rim_count=np.count_nonzero(ring & (np.abs(cloud.depth-depth)<thickness))
        if rim_count>max(3,.7*len(group)):
            rejected.append('CONTINUOUS_BACKGROUND')
            continue
        options.append(group)
    if len(options)!=1:
        reason='MULTIPLE_DEPTH_CLUSTERS' if options else (rejected[0] if rejected else 'SPARSE_FACE')
        return invalid(reason,candidate_points=int(len(indices)))
    group=options[0]
    med=np.median(cloud.base_xyz[group],axis=0)
    return dict(valid=True,reason='FACE_CLUSTER',forward_m=float(med[0]),lateral_m=float(med[1]),
                height_base_m=float(med[2]),optical_depth_m=float(np.median(cloud.depth[group])),
                point_age_ms=float(np.median(dt[group])),support=int(len(group)),
                depth_mad_m=float(np.median(np.abs(cloud.depth[group]-np.median(cloud.depth[group])))),
                face_red_fraction=face_red_fraction,
                reflectivity_median=(float(np.median(cloud.reflectivity[group]))
                                     if cloud.reflectivity is not None else None)),group

