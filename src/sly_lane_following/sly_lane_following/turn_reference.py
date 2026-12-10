"""Finite reference for an observed field fork, registered afresh at every exposure."""
import math
import numpy as np

from .island_handoff import unit, contiguous
from .geometry import pursuit_target


def camera_support(polyline, projector, camera, mask):
    pixels = np.rint(projector.image(polyline, camera)).astype(int)
    height,width = mask.shape
    matched=[]
    for x,y in pixels:
        matched.append(2<=x<width-2 and 2<=y<height-2 and mask[y-2:y+3,x-2:x+3].any())
    good = np.array(matched, dtype=bool)
    return (good.sum()>=4 and np.mean(good)>=.65 and
            any(len(ix)>2 and np.linalg.norm(polyline[ix[-1]]-polyline[ix[0]])>.45
                for ix in contiguous(np.flatnonzero(good))))


def fork_translation(arms, projector, camera, mask, bound):
    """Register both physical arms together; retain PACMod yaw and a bounded translation."""
    if len(arms)!=2 or np.linalg.norm(arms[0][-1]-arms[1][-1])<1.:
        return None
    # Uniform arc sampling prevents a dense arm from dominating the registration.
    def sample(arm):
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(arm,axis=0),axis=1))]
        t=np.linspace(0.,arc[-1],32)
        return np.column_stack([np.interp(t,arc,arm[:,j]) for j in range(2)])
    shapes=np.array([sample(arm) for arm in arms])
    if all(camera_support(arm,projector,camera,mask) for arm in shapes):
        return np.zeros(2)
    axis=np.linspace(-2*bound,2*bound,9)
    shifts=np.array([(x,y) for x in axis for y in axis if x*x+y*y<=(2*bound)**2])
    trials=shapes[None]+shifts[:,None,None,:]
    px=np.rint(projector.image(trials.reshape(-1,2),camera)).astype(int).reshape(len(shifts),2,32,2)
    h,w=mask.shape
    x,y=px[:,:,:,0],px[:,:,:,1]
    if x.min()<0 or x.max()>=w or y.min()<0 or y.max()>=h:
        return None
    import cv2
    x0,x1=max(0,x.min()-8),min(w,x.max()+9)
    y0,y1=max(0,y.min()-8),min(h,y.max()+9)
    dist=cv2.distanceTransform((mask[y0:y1,x0:x1]==0).astype('uint8'),cv2.DIST_L2,5)
    residual=dist[y-y0,x-x0]
    support=np.mean(residual<=2.,axis=-1).min(axis=1)
    cost=np.mean(np.minimum(residual,6.)**2,axis=(1,2))+.5*np.sum(shifts**2,axis=1)/bound**2
    cost[support<.7]=np.inf
    i=int(np.argmin(cost))
    if not np.isfinite(cost[i]):
        return None
    comparable=(cost<=cost[i]+.25)
    if np.max(np.linalg.norm(shifts[comparable]-shifts[i],axis=1))>bound:
        return None
    return shifts[i]

def make_reference(incoming, chosen, rival, width, steering, wheelbase):
    """Keep a measured prefix if there is no feasible tangent-continuous bridge."""
    if len(incoming)<4 or min(map(len,(chosen,rival)))<4:
        return None
    forward=unit(incoming[-1]-incoming[0])
    if (forward@unit(chosen[-1]-chosen[0])<=.35 or forward@unit(rival[-1]-rival[0])>=0):
        return None
    measured=np.asarray(incoming)
    curve_max=math.tan(steering)/wheelbase
    # A connector needs a forward chord and enough distance for both end tangents.
    for start in (len(measured)-2,len(measured)//2,1):
        a=measured[start];ha=unit(a-measured[max(0,start-2)])
        for end in range(1,len(chosen)-1,max(1,len(chosen)//12)):
            b=chosen[end];hb=unit(chosen[end+1]-chosen[end-1])
            chord=b-a; length=np.linalg.norm(chord)
            if not .25<=length<=width or min(ha@chord,hb@chord)<.65*length:
                continue
            t=np.linspace(0,1,31)[:,None]
            bridge=(1-3*t*t+2*t**3)*a+(3*t*t-2*t**3)*b+length*((t-2*t*t+t**3)*ha+(t**3-t*t)*hb)
            step=np.diff(bridge,axis=0);ds=np.linalg.norm(step,axis=1)
            heading=np.unwrap(np.arctan2(step[:,1],step[:,0]))
            curvature=abs(np.diff(heading))/np.maximum((ds[1:]+ds[:-1])/2,1e-9)
            if curvature.max()>curve_max or np.any(step[:,0]<=0):
                continue
            return np.vstack((measured[:start],bridge,chosen[end+1:])), True
    return measured.copy(), False


class TurnReference:
    def __init__(self):
        self.current_arm=None
        self.snapshot=None
        self.cursor=None

    def remember_station(self, stamp, path, role, lookahead):
        # Keep the point actually selected by Pure Pursuit plus its local heading.
        # These two points are only used for comparing candidates at the next exposure.
        target = pursuit_target(path, lookahead)
        closest = int(np.argmin(np.linalg.norm(path - target, axis=1)))
        tangent = unit(path[min(closest+2, len(path)-1)] - path[max(0, closest-2)])
        self.cursor = stamp, np.vstack((target, target + tangent)), role

    def prepare(self, stamp, epoch, approach, segments, rivals, arms, sign, geo):
        chosen=max(segments,key=lambda s:len(s[0]))
        other=max(rivals,key=lambda s:len(s[0]))
        def strip(part):
            runs=contiguous(np.flatnonzero(part[2]))
            ix=max(runs,key=len)
            return part[1][ix]
        route=make_reference(approach,strip(chosen),strip(other),geo.site_width,
                             geo.cfg['max_steering'],geo.cfg['wheelbase'])
        if route is not None:
            self.snapshot=(stamp,epoch,route[0],list(arms),sign,route[1],approach.copy())

    def consume(self,result,stamp,geo,camera):
        if self.snapshot is None or '_field_motion' not in result:
            return
        origin,epoch,stored,arms,sign,joined,approach=self.snapshot
        if not 0<stamp-origin<=3_000_000_000:
            return
        move=lambda points:result['_field_motion'](points,origin)
        try:
            curve=move(stored)
            observed=[move(arm) for arm in arms]
            traveled=np.linalg.norm(move(np.zeros((1,2)))[0])
            prefix=move(approach)
        except ValueError:
            return
        if traveled>geo.site_width/2:
            return
        correction=fork_translation(observed,geo.projector,camera,result['_field_mask'],geo.site_radius)
        if correction is None:
            return
        # The reference may store a bridge, but its driving target must still
        # lie within the finite verified approach until the new arm is accepted.
        curve=curve+correction
        prefix=prefix+correction
        cap=geo.cfg['single_observed_target_max_m']
        distances=np.linalg.norm(curve[:,None]-prefix[None],axis=2).min(axis=1)
        usable=(curve[:,0]>0)&(np.linalg.norm(curve,axis=1)<=cap)&(distances<=geo.site_radius)
        ix=max(contiguous(np.flatnonzero(usable)),key=len)
        if len(ix)<2 or np.linalg.norm(curve[ix[-1]]-curve[ix[0]])<.15:
            return
        points=curve[ix]
        from .handoff import near_evidence
        if near_evidence(result['candidates'],points,geo.site_width,geo.projector,camera,cap)['conflict']:
            return
        return points,dict(observation_mode='field_turn_reference',turn_evidence='registered_reference',
                           reference_stamp_ns=origin,reference_epoch=epoch,reference_travel_m=float(traveled),
                           reference_joined=joined,lane_width_m=geo.site_width,width_updated=False,
                           reliable_forward_end_m=float(points[-1,0]))

    def same_station(self,stamp,previous,role):
        if self.current_arm is None or self.current_arm[0]!=stamp:
            return
        _,segments,sign,geo,camera,result=self.current_arm
        if role!=('left' if sign<0 else 'right'):
            return
        cap=geo.cfg['single_observed_target_max_m']
        heading=unit(previous[-1]-previous[0])
        from .handoff import near_evidence
        for edge,center,good,pixels in segments:
            good=good & (np.linalg.norm(edge,axis=1)<=cap) & (np.linalg.norm(center,axis=1)<=cap)
            for run in contiguous(np.flatnonzero(good)):
                if len(run)<4:continue
                start=int(np.argmin(np.linalg.norm(center[run]-previous[0],axis=1)))
                part=run[start:]
                if len(part)<4:continue
                distance=np.linalg.norm(center[part]-center[part[0]],axis=1)
                part=part[distance<=.65]
                curve=center[part]
                if (len(curve)<4 or np.linalg.norm(curve[0]-previous[0])>geo.site_radius
                        or np.linalg.norm(curve[-1]-curve[0])<.30
                        or np.any(np.diff(curve[:,0])<=0) or unit(curve[-1]-curve[0])@heading<.9):
                    continue
                if near_evidence(result['candidates'],curve,geo.site_width,geo.projector,camera,cap)['conflict']:
                    continue
                return curve,dict(observation_mode='single_'+role,observed_role=role,observed_id=None,
                    observed_pixels=pixels[part].tolist(),selection='observed_island_turn',turn_evidence='registered_station',
                    lane_width_m=geo.site_width,width_radius_m=geo.site_radius,width_updated=False,
                    reliable_forward_end_m=float(curve[-1,0]))

    def select(self, original, alternate, stamp, motion, lookahead):
        """Choose a supported forward station on the same turn after source changes."""
        if alternate is None or original is None or self.cursor is None or motion is None:
            return original if original is not None else alternate
        seen,points,role=self.cursor
        if not 0<stamp-seen<=150_000_000 or original[1].get('observed_role')!=role:
            return original
        try:
            previous=motion(points,seen)
        except ValueError:
            return original
        heading=unit(previous[-1]-previous[0])
        retreat=(pursuit_target(original[0],lookahead)-previous[0])@heading
        if retreat>=-.25:
            return original
        observed=self.same_station(stamp,previous,role)
        if observed is not None:
            return observed
        # Prefer the existing observation if its supported arc reaches the
        # preceding target station; trim only at an actually observed sample.
        curve,meta=original
        ds=(curve-previous[0])@heading
        for idx in np.flatnonzero(ds>=-.15):
            if len(curve)-idx>=4 and np.linalg.norm(curve[-1]-curve[idx])>=.30:
                return curve[idx:],meta
        candidate=alternate[0]
        if (alternate[1].get('observed_role')==role and
                np.linalg.norm(candidate[0]-previous[0])<np.linalg.norm(curve[0]-previous[0]) and
                unit(candidate[-1]-candidate[0])@heading>.8):
            return alternate
        return original
