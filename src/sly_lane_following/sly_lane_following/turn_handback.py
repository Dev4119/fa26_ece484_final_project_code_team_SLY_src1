"""Field-turn identity checks for the controller, using only measured paint and motion."""
from collections import deque
import math

import cv2
import numpy as np


def unit(vector):
    length = np.linalg.norm(vector)
    if length < 1e-6:
        raise ValueError('TURN_DEGENERATE_ARC')
    return vector / length


def offset(curve, half_width):
    tangent = np.gradient(curve, axis=0)
    lengths = np.linalg.norm(tangent, axis=1)
    if np.any(lengths < 1e-6):
        raise ValueError('TURN_DEGENERATE_ARC')
    normals = np.column_stack((-tangent[:, 1], tangent[:, 0])) / lengths[:, None]
    return curve + half_width * normals


def runs(indices):
    return np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1)


def resample(curve):
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(curve, axis=0), axis=1))]
    samples = np.linspace(0., arc[-1], 1 + math.ceil(arc[-1] / .06))
    return np.column_stack([np.interp(samples, arc, curve[:, dim]) for dim in (0, 1)])


class Paint:
    def __init__(self, projector, camera, mask, frame):
        self.projector, self.camera, self.mask, self.frame = projector, camera, mask, frame

    def supported(self, lane, width, *, incoming):
        """Associate path and boundary by their local normal, even on a transverse arc."""
        side = {'single_left': 1, 'single_right': -1}.get(lane.mode)
        curve = np.asarray(lane.path)
        if not side or len(curve) < 3 or not lane.current_paint or lane.image_frame != self.frame:
            raise ValueError('TURN_NO_SIGNED_PAINT')
        edge = offset(curve, side * width / 2)
        p = np.rint(self.projector.image(edge, self.camera)).astype(int)
        h,w = self.mask.shape
        good = ((p[:,0] >= 0) & (p[:,0] < w) & (p[:,1] >= 0) & (p[:,1] < h)
                & (np.linalg.norm(edge,axis=1) <= 7.))
        # The incoming reference is evidence for identity only. A new command
        # must come entirely from current target-range geometry.
        if not incoming:
            good &= np.linalg.norm(curve,axis=1) <= 7.
        for i in np.flatnonzero(good):
            x,y = p[i]
            good[i] = self.mask[max(0,y-2):y+3,max(0,x-2):x+3].any()
        pieces = [s for s in runs(np.flatnonzero(good)) if len(s)>=3 and
                  np.linalg.norm(curve[s[-1]]-curve[s[0]]) >= .30]
        if len(pieces) != 1:
            raise ValueError('TURN_PAINT_SUPPORT_AMBIGUOUS')
        idx = pieces[0]
        return curve[idx], p[idx]

    def outer_stripe(self, pixels, limit, width):
        """Extend the confirmed outer stripe only through its connected current paint."""
        _,labels = cv2.connectedComponents((self.mask!=0).astype('uint8'))
        keys=labels[pixels[:,1],pixels[:,0]]
        keys=np.unique(keys[keys!=0])
        if len(keys)!=1:
            return None
        ys,xs=np.where(labels==keys[0])
        ground,ok=self.projector.project(np.column_stack((xs,ys)),self.camera)
        seeds,_=self.projector.project(pixels,self.camera)
        heading=unit(seeds[-1]-seeds[0])
        along=(ground-seeds[0])@heading
        lateral=(ground-seeds[0])@np.array([-heading[1],heading[0]])
        ok &= ((np.linalg.norm(ground,axis=1)<=limit) & (np.abs(lateral)<width*.12)
               & (along>-.5) & (along<np.linalg.norm(seeds[-1]-seeds[0])+width/2))
        points=[]
        for row in np.unique(ys[ok])[::-1]:
            hits=xs[ok & (ys==row)]
            if hits.max()-hits.min()+1==len(hits):
                points.append([np.median(hits),row])
        if len(points)<4:
            return None
        result,_=self.projector.project(points,self.camera)
        return result

    def cap_arms(self, pixels, width):
        """Two painted arms must actually join in the local patch around the observed tip."""
        h,w = self.mask.shape
        mid = np.median(pixels,axis=0)
        ground,valid = self.projector.project([mid],self.camera)
        if not valid[0]:
            raise ValueError('TURN_NO_VISIBLE_JOIN')
        x,y = ground[0]
        box = self.projector.image([[x-.35,y+width],[x+1.5,y-width],
                                    [x-.35,y-width],[x+1.5,y+width]],self.camera)
        x0,y0 = np.maximum(np.floor(box.min(axis=0)).astype(int), [0,0])
        x1,y1 = np.minimum(np.ceil(box.max(axis=0)).astype(int)+1,[w,h])
        if x0>=x1 or y0>=y1:
            raise ValueError('TURN_NO_VISIBLE_JOIN')
        patch = self.mask[y0:y1,x0:x1]
        _,labels = cv2.connectedComponents((patch!=0).astype('uint8'))
        ids = set()
        for u,v in pixels[::max(1,len(pixels)//8)]:
            u,v = u-x0,v-y0
            if 0<=v<labels.shape[0] and 0<=u<labels.shape[1]:
                ids.update(np.unique(labels[max(0,v-2):v+3,max(0,u-2):u+3]))
        ids.discard(0)
        if len(ids)!=1:
            raise ValueError('TURN_NO_VISIBLE_JOIN')
        label = ids.pop()
        ys = np.flatnonzero((labels==label).any(axis=1))
        # Isolated pixels and quantization holes are common at a flat apex.
        # Use only rows with two distinct bands of connected paint. Do not
        # invent samples at a missing row or bridge disconnected components.
        pairs = []
        for row in ys[::-1]:
            hits = np.flatnonzero(labels[row]==label)
            bands = [band for band in np.split(hits,np.flatnonzero(np.diff(hits)>4)+1)
                     if len(band)>=3]
            if len(bands)==2 and bands[1][0]-bands[0][-1]>=8:
                pairs.append((row,[(x0+float(np.median(band)), y0+row) for band in bands]))
        if not pairs:
            raise ValueError('TURN_TWO_ARMS_UNOBSERVED')
        sections=np.split(np.arange(len(pairs)),np.flatnonzero(np.diff([p[0] for p in pairs])!=-1)+1)
        section=next((indices for indices in sections if len(indices)>=8),None)
        if section is None or ys[-1]-pairs[section[0]][0] > .35*(y1-y0):
            raise ValueError('TURN_TWO_ARMS_UNOBSERVED')
        arms=[[pairs[i][1][side] for i in section] for side in (0,1)]
        out = []
        for arm in arms:
            pts,ok = self.projector.project(arm,self.camera)
            if not ok.all() or np.linalg.norm(pts[-1]-pts[0]) < .5:
                raise ValueError('TURN_TWO_ARMS_UNOBSERVED')
            out.append(pts)
        return out


def agrees_in_corridor(current, reference, width, *, consecutive=False):
    """Require a finite common neighborhood and a forward, compatible local heading."""
    a,b = resample(current), resample(reference)
    distances = np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2)
    nearest = np.argmin(distances,axis=1)
    radius, angle = (.30, 20) if consecutive else (min(.45, width*.14), 55)
    tight = distances[np.arange(len(a)),nearest] <= radius
    for part in runs(np.flatnonzero(tight)):
        if len(part)<3 or np.linalg.norm(a[part[-1]]-a[part[0]]) < .24:
            continue
        # At a bend the latest tangent can rotate; compare only near the association.
        direction = unit(a[part[-1]]-a[part[0]])
        i = nearest[part[len(part)//2]]
        prior = unit(b[min(i+3,len(b)-1)]-b[max(0,i-3)])
        if direction@prior >= math.cos(math.radians(angle)):
            return True
    return False


class TurnHandback:
    def __init__(self, width):
        self.width = width
        self.history = deque(maxlen=6)
        self.outer = deque(maxlen=16)
        self.reference_sources = {}
        self.outgoing = None
        self.exit_observations=0

    def clear(self):
        self.history.clear()
        self.outer.clear()
        self.reference_sources.clear()
        self.outgoing = None
        self.exit_observations=0

    def record_reference(self,lane,paint):
        from .island_handoff import outline,cap_circle,portions
        if (not lane.current_paint or lane.outer_stamp_ns or lane.stamp_ns in self.reference_sources
                or lane.error() or paint is None or lane.image_frame!=paint.frame):
            return
        curve=np.asarray(lane.path)
        if len(curve)<4 or np.linalg.norm(curve[-1]-curve[0])<.30:
            return
        direction=unit(curve[-1]-curve[0])
        sign=-1 if lane.mode=='single_right' else 1
        if sign*direction[1]<.35:
            return
        cfg=paint.projector.cfg
        catalog=[]
        for pair in outline(paint.mask,paint.projector,paint.camera,cfg['boundary_range_m']):
            circle=cap_circle(pair,paint.projector,paint.camera,self.width,cfg['field_width_radius_m'])
            if circle is None:
                continue
            arms=[]
            for pix in (pair[1],pair[0]) if sign<0 else pair:
                parts=list(portions(pix,paint.projector,paint.camera,self.width,circle,cfg['field_width_radius_m']))
                if not parts:break
                arm=max(parts,key=lambda pt:len(pt[0]))[0]
                arms.append(arm[::max(1,len(arm)//45)])
            if (len(arms)==2 and all(len(a)>=2 and np.linalg.norm(a[-1]-a[0])>.30 for a in arms)
                    and direction@unit(arms[0][-1]-arms[0][0])>.35
                    and direction@unit(arms[1][-1]-arms[1][0])<0):
                catalog.append(arms)
        if len(catalog)==1:
            self.reference_sources[lane.stamp_ns]=(lane.epoch,curve,catalog[0])
            while len(self.reference_sources)>12:
                del self.reference_sources[min(self.reference_sources)]

    def registered_reference(self,lane,paint,motion):
        from .island_handoff import align_paint
        from .turn_reference import fork_translation
        origin=lane.reference_stamp_ns
        item=self.reference_sources.get(origin)
        if item is None or item[0]!=lane.epoch or paint is None or paint.frame!=lane.image_frame:
            raise ValueError('TURN_REFERENCE_SOURCE_UNKNOWN')
        if not 0<lane.stamp_ns-origin<=3_000_000_000:
            raise ValueError('TURN_REFERENCE_EXPIRED')
        def move(points):
            return align_paint(motion,points,origin,lane.stamp_ns,self.width)
        if np.linalg.norm(move([[0.,0.]])[0])>self.width/2:
            raise ValueError('TURN_REFERENCE_DISTANCE')
        curve=np.asarray(lane.path)
        arms=[move(arm) for arm in item[2]]
        correction=fork_translation(arms,paint.projector,paint.camera,paint.mask,paint.projector.cfg['field_width_radius_m'])
        if correction is None:
            raise ValueError('TURN_REFERENCE_REGISTRATION_LOST')
        approach=move(item[1])+correction
        if (len(curve)<2 or np.max(np.linalg.norm(curve,axis=1))>paint.projector.cfg['single_observed_target_max_m']
                or np.linalg.norm(curve[:,None]-approach[None],axis=2).min(axis=1).max()>paint.projector.cfg['field_width_radius_m']
                or unit(curve[-1]-curve[0])@unit(approach[-1]-approach[0])<.8):
            raise ValueError('TURN_REFERENCE_OUTSIDE_APPROACH')

    def fused_turn(self, lane, paint, motion):
        """Reconstruct both island hypotheses using this exposure and earlier signed paint."""
        from .island_handoff import outline, cap_circle, portions, match_arc, align_paint
        cfg = paint.projector.cfg
        width = self.width
        bound = cfg['field_width_radius_m']
        reach = cfg['single_observed_target_max_m']
        curve = np.asarray(lane.path)
        if (not lane.current_paint or lane.image_frame != paint.frame or len(curve)<4
                or np.linalg.norm(curve[-1]-curve[0]) < .30 or np.any(np.linalg.norm(curve,axis=1)>reach)):
            raise ValueError('TURN_TARGET_UNSUPPORTED')
        role = 1 if lane.mode == 'single_left' else -1
        sign = -role
        if sign*unit(curve[-1]-curve[0])[1] < .35:
            raise ValueError('TURN_WRONG_BRANCH_DIRECTION')
        sources = []
        for seen, epoch, direction, center, outer in self.outer:
            if (direction != sign or epoch.rpartition(':')[0] != lane.epoch.rpartition(':')[0]
                    or abs(seen-lane.outer_stamp_ns)>500_000_000 or seen>=lane.stamp_ns):
                continue
            try:
                moved = align_paint(motion,np.vstack([center,outer]),seen,lane.stamp_ns,width)
            except ValueError:
                continue
            sources.append((moved[:len(center)], moved[len(center):]))
        if len(sources)<2:
            raise ValueError('TURN_OUTER_HISTORY_UNAVAILABLE')
        hypotheses = []
        for pair in outline(paint.mask,paint.projector,paint.camera,cfg['boundary_range_m']):
            circle = cap_circle(pair,paint.projector,paint.camera,width,bound)
            if circle is None:
                continue
            arm_results = []
            for pixels in pair:
                path_matches = supported = False
                for edge, center, good, strip in portions(pixels,paint.projector,paint.camera,width,circle,bound):
                    if len(center)<4:
                        continue
                    outward = center-edge
                    for part in runs(np.flatnonzero(good)):
                        if len(part)<4 or np.linalg.norm(center[part[-1]]-center[part[0]])<.30:
                            continue
                        if match_arc(curve,center[part],bound,25).all():
                            path_matches = True
                        # Both a finite overlap with the historical center and
                        # an actual finite opposite stripe at lane-width distance.
                        votes = np.zeros(len(part),dtype=int)
                        for before, outside in sources:
                            close = match_arc(center[part],before,cfg['center_agreement_m']+bound,55)
                            projected = center[part]+outward[part]
                            error = np.linalg.norm(projected[:,None]-outside[None],axis=2).min(axis=1)
                            votes += close & (error<=cfg['width_change_max_m']+bound)
                        if any(len(ix)>=4 and np.linalg.norm(center[part[ix[-1]]]-center[part[ix[0]]])>=bound
                               for ix in runs(np.flatnonzero(votes>=2))):
                            supported = True
                arm_results.append((path_matches,supported))
            chosen, rival = arm_results[1 if sign<0 else 0],arm_results[0 if sign<0 else 1]
            if chosen[0] or rival[0]:
                hypotheses.append((chosen,rival))
        if len(hypotheses)!=1 or hypotheses[0] != ((True,True),(False,False)):
            raise ValueError('TURN_FUSED_BRANCH_AMBIGUOUS')
        return curve


    def continue_exit(self,lane,paint,motion):
        """Keep checking the selected arm after admission, including same-epoch inputs."""
        from .island_handoff import align_paint
        origin,epoch,sign,previous=self.outgoing
        if lane.epoch!=epoch or not 0<lane.stamp_ns-origin<=5_000_000_000:
            raise ValueError('TURN_CONTINUITY_EXPIRED')
        before=align_paint(motion,previous,origin,lane.stamp_ns,self.width)
        curve=np.asarray(lane.path)
        overlap=agrees_in_corridor(curve,before,self.width,consecutive=True)
        heading=unit(curve[-1]-curve[0])
        if overlap and (lane.mode=='dual' or lane.current_paint and abs(heading[1])<.35):
            self.outgoing=None
            return
        if (not lane.current_paint or lane.mode!=('single_left' if sign<0 else 'single_right')
                or sign*heading[1]<=0 or sign*curve[0,1]<=0):
            raise ValueError('TURN_EXIT_CHANGED_BRANCH')
        if not overlap:
            # Adjacent short arcs may have no shared stations. Re-establish
            # the signed side against actual current paint before switching.
            supported,_=paint.supported(lane,self.width,incoming=False)
            if (unit(supported[-1]-supported[0])@unit(before[-1]-before[0]))<math.cos(math.radians(45)):
                raise ValueError('TURN_EXIT_HEADING_CONFLICT')
            delta=curve[0]-before[0]
            normal=np.array([-heading[1],heading[0]])
            if abs(delta@normal)>self.width*.14 or abs(delta@heading)>self.width/2:
                raise ValueError('TURN_EXIT_POSITION_CONFLICT')
        # Return ownership to the ordinary near-paint tracker once it has
        # independently held the correct side on consecutive fresh exposures.
        try:
            ordinary,_=paint.supported(lane,self.width,incoming=False)
            measured = sign*unit(ordinary[-1]-ordinary[0])[1]>.35 and overlap
        except ValueError:
            measured=False
        self.exit_observations=(self.exit_observations+1 if measured and lane.stamp_ns-origin<=150_000_000 else 0)
        self.outgoing=None if self.exit_observations>=3 else (lane.stamp_ns,epoch,sign,curve.copy())

    def remember(self, lane, paint):
        if getattr(lane,'reference_stamp_ns',0):
            return
        try:
            curve,pixels = paint.supported(lane,self.width,incoming=True)
            heading = unit(curve[-1]-curve[0])
            sign = int(np.sign(heading[1]))
            if abs(heading[1]) < .35 or sign*curve[0,1]<=0:
                raise ValueError('STRAIGHT_APPROACH')
        except ValueError:
            self.history.clear()
            return
        if self.history:
            old,old_sign,previous,epoch = self.history[-1]
            if (epoch!=lane.epoch or sign!=old_sign or not 0<lane.stamp-old<=.15
                    or not agrees_in_corridor(curve,previous,self.width,consecutive=True)):
                self.history.clear()
        self.history.append((lane.stamp,sign,curve,lane.epoch))
        if (getattr(lane,'stamp_ns',0) and not getattr(lane,'outer_stamp_ns',0)
                and lane.mode == ('single_right' if sign<0 else 'single_left')):
            # supported() already looked up this stripe on the exact stamped mask.
            outer = paint.outer_stripe(pixels,paint.projector.cfg['single_observed_target_max_m'],self.width)
            if outer is not None and (not self.outer or self.outer[-1][0]!=lane.stamp_ns):
                self.outer.append((lane.stamp_ns,lane.epoch,sign,np.array(lane.path),outer))


    def match(self, lane, paint, motion, epoch, lost):
        if len(self.history)<3:
            raise ValueError('TURN_APPROACH_UNCONFIRMED')
        stamp,sign,curve,old_epoch = self.history[-1]
        if old_epoch != epoch or abs(lost-stamp)>.5:
            raise ValueError('TURN_APPROACH_EXPIRED')
        if getattr(lane,'turn_verified',False):
            motion.align_turn(stamp,curve,lane.stamp,sign,self.width)
            current = np.asarray(lane.path)
            if lane.mode != ('single_left' if sign<0 else 'single_right'):
                raise ValueError('TURN_NO_COMMON_ARC')
            return current
        current,pixels = paint.supported(lane,self.width,incoming=False)
        if lane.mode != ('single_left' if sign<0 else 'single_right'):
            raise ValueError('TURN_WRONG_BOUNDARY_SIDE')
        if sign * unit(current[-1]-current[0])[1] < .35:
            raise ValueError('TURN_WRONG_BRANCH_DIRECTION')
        reference = motion.align_turn(stamp,curve,lane.stamp,sign,self.width)
        if not agrees_in_corridor(current,reference,self.width):
            raise ValueError('TURN_NO_COMMON_ARC')
        left,right = paint.cap_arms(pixels,self.width)
        chosen,other = (right,left) if sign<0 else (left,right)
        if (sign*unit(chosen[-1]-chosen[0])[1] < .2
                or sign*unit(other[-1]-other[0])[1] > -.2):
            raise ValueError('TURN_BRANCH_AMBIGUOUS')
        # Compare both *observed* arms. At equal forward stations the selected
        # paint must extend onto the intended side of the physical fork.
        stripe = offset(current,-sign*self.width/2)
        lo,hi = max(chosen[0,0],other[0,0]),min(chosen[-1,0],other[-1,0])
        if hi<=lo:
            raise ValueError('TURN_TWO_ARMS_UNOBSERVED')
        near_x = np.clip(stripe[:,0],lo,hi)
        cut = (np.interp(near_x,chosen[:,0],chosen[:,1])+
               np.interp(near_x,other[:,0],other[:,1]))/2
        if np.median(sign*(stripe[:,1]-cut)) < .08*self.width:
            raise ValueError('TURN_BRANCH_NOT_SEPARATED')
        rival = offset(other,-sign*self.width/2)
        if agrees_in_corridor(rival,reference,self.width):
            raise ValueError('TURN_COMPETING_ARC')
        return current
