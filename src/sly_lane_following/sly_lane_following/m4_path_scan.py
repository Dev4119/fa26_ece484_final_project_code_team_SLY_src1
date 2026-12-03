"""Point-cloud support and obstacles in the current visual path's swept strip."""
import math

import numpy as np

from .stop_range import _MOUNTS, _points


def path_clearance(cloud, path, platform, front, rear, audit=None):
    """Return (supported range, closest obstacle), both from the bumper in metres."""
    frame, _, mount, _ = _MOUNTS[platform]
    if cloud.header.frame_id.split('::')[-1].lstrip('/') != frame or not path:
        return None, None
    xyz,_ = _points(cloud)
    valid=np.isfinite(xyz).all(axis=1) & (xyz[:,0]**2+xyz[:,1]**2 < 25.**2)
    base=xyz[valid]@mount[:3,:3].astype(np.float32).T + mount[:3,3].astype(np.float32)
    ground_z = -.446 if platform=='sim' else -.268
    z=base[:,2]-ground_z
    keep=(base[:,0]>front) & (base[:,0]<18.) & (np.abs(base[:,1])<13.) & (z>-.18) & (z<2.3)
    base,z=base[keep],z[keep]
    if len(base)==0:
        return None,None
    # Use the current centerline only. Retain its near tangent up to the first
    # measured point. Path width includes tires plus a small lateral allowance.
    route=np.asarray([(0.,0.)]+[(x-rear,y) for x,y in path if x>rear],float)
    if len(route)<2:
        return None,None
    ds=np.linalg.norm(np.diff(route,axis=0),axis=1)
    route=route[np.r_[True,ds>.01]]
    if len(route)<2:
        return None,None
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(route,axis=0),axis=1))]
    # Reduce closely-spaced path knots before point-to-segment queries.
    anchors=np.r_[np.arange(0.,s[-1],1.),s[-1]]
    pts=np.column_stack([np.interp(anchors,s,route[:,axis]) for axis in (0,1)])
    best=np.full(len(z),np.inf)
    side=np.zeros(len(z));station=np.zeros(len(z))
    for start,end,a in zip(pts[:-1],pts[1:],anchors):
        delta=end-start
        length=np.linalg.norm(delta)
        if length<.01:
            continue
        ux,uy=delta/length
        dx,dy=base[:,0]-start[0],base[:,1]-start[1]
        along=ux*dx+uy*dy
        lateral=ux*dy-uy*dx
        distance=lateral**2+(along-np.clip(along,0,length))**2
        idx=distance<best
        best[idx]=distance[idx]
        side[idx]=lateral[idx]
        station[idx]=a+np.clip(along[idx],0,length)
    half_width=.85 if platform=='sim' else .86
    inside=(best<half_width**2)&(station>front)
    # Ignore the rounded cap beyond the measured far endpoint.
    inside &= station<s[-1]-.005
    hit=inside&(z>.12)
    obstacle=max(0.,float(np.min(station[hit])-front)) if np.any(hit) else math.inf
    # The roof scanner first sees the floor several metres ahead. Use the
    # footprint of the measured path at that range, or at its last measured
    # knot if closer, to choose which bearings need road-surface support.
    # An off-path platform edge must not veto a turn back toward the road.
    radius=np.hypot(base[:,0],base[:,1])
    floor=(np.abs(z)<.11)&(radius<16.)
    if not np.any(floor):
        return None,obstacle
    check_station=min(s[-1],float(np.min(radius[floor])))
    gate=np.array([np.interp(check_station,s,route[:,axis]) for axis in (0,1)])
    direction=math.atan2(gate[1],gate[0])
    relative_bearing=np.arctan2(base[:,1],base[:,0])-direction
    span=math.atan2(half_width,float(np.linalg.norm(gate)))
    edges=np.array([-1.,-1./3,1./3,1.])*span
    counts=[]
    horizons=[]
    for low,high in zip(edges,edges[1:]):
        band=floor&(relative_bearing>low)&(relative_bearing<=high)
        counts.append(int(np.count_nonzero(band)))
        if counts[-1]>=2:
            horizons.append(float(np.max(radius[band]))-front)
    if audit is not None:
        audit.update(floor_bins=counts, floor_bearing_rad=direction,
                     path_horizon_m=s[-1]-front)
    if len(horizons)!=3:
        return None,obstacle
    return min(obstacle,s[-1]-front,*horizons),obstacle
