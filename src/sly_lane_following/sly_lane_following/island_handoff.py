"""Associate both visible arms of a field island with the incoming measured lane."""
from bisect import bisect_right
from collections import deque
import math

import cv2
import numpy as np

from .handoff import near_evidence


def align_paint(motion, path, source_ns, stamp_ns, width):
    source, now = source_ns*1e-9, stamp_ns*1e-9
    if not 0 < now-source <= 5. or not motion.samples:
        raise ValueError('ISLAND_MOTION_UNAVAILABLE')
    # Integrate feedback only up to the exposure. Far boundary points are
    # legitimate association features, so a driving-target range test does
    # not apply to this coordinate transform.
    samples = list(motion.samples)
    i = bisect_right([sample[0] for sample in samples], source)-1
    if i < 0:
        raise ValueError('ISLAND_MOTION_GAP')
    x = y = yaw = travel = 0.
    start = source
    for j in range(i, len(samples)):
        t, speed, wheel, _ = samples[j]
        end = min(now, samples[j+1][0]) if j+1 < len(samples) else now
        if end-t > .1 or start<t or end < start:
            raise ValueError('ISLAND_MOTION_GAP')
        ds = speed*(end-start)
        dyaw = ds*math.tan(wheel)/motion.wheelbase
        chord = ds if abs(dyaw)<1e-8 else ds*math.sin(dyaw/2)/(dyaw/2)
        x += chord*math.cos(yaw+dyaw/2)
        y += chord*math.sin(yaw+dyaw/2)
        yaw += dyaw
        travel += ds
        if end == now:
            break
        start = end
    if travel > width or abs(yaw) > math.radians(35):
        raise ValueError('ISLAND_MOTION_RANGE')
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(path)-[x, y]) @ np.array([[c, -s], [s, c]])


def contiguous(indices):
    return np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1)


def unit(vector):
    return vector / max(np.linalg.norm(vector), 1e-9)


def outline(mask, projector, camera, far):
    """Track bottom-facing paint on a rounded end. Only actual mask pixels are returned."""
    height, width = mask.shape
    top = int(np.clip(projector.image([[far, 0.]], camera)[0, 1], 0, height))
    if top >= height:
        return
    roi = mask[top:]
    # Group short segmentation breaks for identity. Missing pixels remain holes
    # in both returned arms and can never be used to calculate a driving target.
    kernel = np.ones((1, max(3, width // 80)), np.uint8)
    grouped = cv2.morphologyEx(roi, cv2.MORPH_CLOSE, kernel)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(grouped)
    for label, (x, y, w, h, _) in enumerate(stats[1:], 1):
        if w < width // 10 or h < 8:
            continue
        yy, xx = np.nonzero((labels[y:y+h, x:x+w] == label) & (roi[y:y+h, x:x+w] != 0))
        if not len(xx):
            continue
        high = np.full(w, -1)
        low = np.full(w, h)
        np.maximum.at(high, xx, yy)
        np.minimum.at(low, xx, yy)
        counts = np.bincount(xx, minlength=w)
        observed = (counts >= 1) & (high-low < 18) & (high-low+1 == counts)
        cols = np.flatnonzero(observed)
        if len(cols) < width // 12:
            continue
        mid = (high[cols] + low[cols]) / 2
        peak = mid.max()
        apex = np.median(cols[mid >= peak - .75])
        strips = []
        for side in (-1, 1):
            take = np.flatnonzero(side * (cols-apex) >= 0)[::side]
            if len(take) < 16 or peak-mid[take].min() < 5:
                break
            # A single arm must recede from the apex before its far end folds.
            px = np.column_stack((x+cols[take], top+y+mid[take]))
            strips.append(px)
        if len(strips) == 2:
            yield strips


def cap_circle(pair, projector, camera, width, error_radius):
    """Estimate the shared local normal from both observed arms of a rounded cap."""
    samples = []
    for pixels in pair:
        arm, valid = projector.project(pixels, camera)
        near = arm[valid & (np.linalg.norm(arm-arm[0], axis=1) < .7*width)]
        if len(near) < 6 or np.linalg.norm(near[-1]-near[0]) < 1.:
            return None
        samples.append(near[np.linspace(0, len(near)-1, 24, dtype=int)])
    points = np.vstack(samples)
    origin = points.mean(axis=0)
    xy = points-origin
    matrix = np.column_stack((2*xy, np.ones(len(xy))))
    if np.linalg.cond(matrix)>50:
        return None
    solution = np.linalg.lstsq(matrix, (xy*xy).sum(axis=1), rcond=None)[0]
    circle = origin+solution[:2]
    lengths = np.linalg.norm(points-circle, axis=1)
    radius = float(np.median(lengths))
    if radius <= error_radius or np.max(abs(lengths-radius)) > error_radius:
        return None
    return circle, radius


def match_arc(curve, reference, distance, angle):
    """Mask of points agreeing with a finite measured segment and its direction."""
    separation = np.linalg.norm(curve[:, None, :] - reference[None, :, :], axis=2)
    nearest = separation.argmin(axis=1)
    direction = np.gradient(curve, axis=0)
    direction /= np.maximum(np.linalg.norm(direction, axis=1, keepdims=True), 1e-9)
    other = np.gradient(reference, axis=0)[nearest]
    other /= np.maximum(np.linalg.norm(other, axis=1, keepdims=True), 1e-9)
    return ((separation[np.arange(len(curve)), nearest] <= distance)
            & (np.sum(direction*other, axis=1) >= math.cos(math.radians(angle))))


def portions(pixels, projector, camera, width, circle, error_radius):
    origin, radius = circle
    jumps = np.flatnonzero(abs(np.diff(pixels[:, 0])) != 1) + 1
    for strip in np.split(pixels, jumps):
        if len(strip) < 5:
            continue
        raw, valid = projector.project(strip, camera)
        radial = raw-origin
        size = np.linalg.norm(radial, axis=1)
        outward = radial/np.maximum(size[:, None], 1e-9)
        # Limit both the boundary and its offset to angles occupied by paint in
        # this exposure. The fitted circle supplies normals, never missing arcs.
        edge = origin+radius*outward
        center = edge+width/2*outward
        good = valid & (abs(size-radius) <= error_radius)
        yield edge, center, good, strip


def opposite_paint(edge, center, sign, outside, width, tolerance):
    """Intersect inward normals with *finite* opposite paint, checking measured width."""
    normal = (center-edge)/(width/2)
    tangent = sign*np.column_stack((normal[:,1], -normal[:,0]))
    segments = np.diff(outside, axis=0)
    delta = outside[None, :-1] - edge[:, None]
    def cross(a, b):
        return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]
    den = cross(normal[:, None], segments)
    den[abs(den)<1e-8] = np.nan
    lengths = cross(delta, segments) / den
    fractions = cross(delta, normal[:, None]) / den
    direction = tangent @ segments.T / np.maximum(np.linalg.norm(segments, axis=1), 1e-9)
    return np.any((fractions>=0) & (fractions<=1) & (abs(lengths-width)<=tolerance)
                  & (direction>=math.cos(math.radians(36))), axis=1)


class IslandHandoff:
    def __init__(self):
        self.anchor = None
        from .turn_reference import TurnReference
        self.reference = TurnReference()
        self.inner = None
        self.outer_arcs = deque(maxlen=10)
        self.last_stamp = None
        self.approach_pair = None
        self.arms = None
        self.confirmations = 0
        self.diagnostic = {}

    def observe(self, stamp, path, sign, result, camera, geo, meta):
        # Record only primary approach paint, before any handoff fallback is run.
        if not sign or len(path) < 3:
            self.anchor = self.arms = None
            self.confirmations = 0
            self.inner = None
            self.outer_arcs.clear()
            self.reference.snapshot=self.reference.cursor=None
            self.approach_pair = None
            return
        if self.anchor and self.anchor[2] != sign:
            self.arms = None
            self.confirmations = 0
            self.inner = None
            self.outer_arcs.clear()
            self.reference.snapshot=self.reference.cursor=None
            self.approach_pair = None
        self.anchor = stamp, path.copy(), sign
        expected = 'single_right' if sign < 0 else 'single_left'
        if meta.get('observation_mode') != expected or '_field_motion' not in result:
            return
        signed = next((c for c in result['candidates'] if c['id'] == meta.get('observed_id')), None)
        if signed is None:
            return
        pixels = np.asarray(signed['points'], dtype=float)
        edge, ok = geo.projector.project(pixels, camera)
        xy = np.rint(pixels).astype(int)
        mask = result['_field_mask']
        h, w = mask.shape
        ok &= ((np.linalg.norm(edge, axis=1) <= geo.cfg['single_observed_target_max_m'])
               & (xy[:,0] >= 0) & (xy[:,0] < w) & (xy[:,1] >= 0) & (xy[:,1] < h))
        for i in np.flatnonzero(ok):
            x,y = xy[i]
            ok[i] = mask[max(0,y-2):y+3,max(0,x-2):x+3].any()
        for run in contiguous(np.flatnonzero(ok)):
            stripe = edge[run]
            if len(run) >= 3 and np.linalg.norm(stripe[-1]-stripe[0]) >= .30:
                if stripe[-1, 0] < stripe[0, 0]:
                    stripe = stripe[::-1]
                distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(stripe, axis=0), axis=1))]
                if len(stripe)<5 or distance[-1]<.30:
                    continue
                # Smooth pixel quantization in the historical boundary itself:
                # local segment headings should describe paint, not pixel stairs.
                t = distance/distance[-1]
                design = np.column_stack((t*t, t, np.ones(len(t))))
                coeff = np.linalg.lstsq(design, stripe, rcond=None)[0]
                fitted = design @ coeff
                if np.max(np.linalg.norm(fitted-stripe, axis=1)) > geo.site_radius/2:
                    continue
                self.outer_arcs.append((stamp, fitted))
                break

    def observe_inner(self, stamp, path, meta, geo, camera):
        # Remember only independently accepted paths and their actual source pixels.
        if self.anchor is None or self.approach_pair is None or not meta.get('turn_evidence'):
            return
        sign = self.anchor[2]
        if (meta.get('observed_role') != ('left' if sign < 0 else 'right')
                or sign*unit(path[-1]-path[0])[1] <= .35):
            return
        pixels = meta.get('observed_pixels')
        if pixels is None or len(pixels) < 4:
            return
        ground, valid = geo.projector.project(pixels, camera)
        ground = ground[valid]
        if len(ground) < 4:
            return
        tangent = np.gradient(path, axis=0)
        tangent /= np.maximum(np.linalg.norm(tangent, axis=1, keepdims=True), 1e-9)
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        expected = path - sign * geo.site_width / 2 * normal
        errors = np.linalg.norm(expected[:, None]-ground[None], axis=2)
        nearest = np.argmin(errors, axis=1)
        runs = contiguous(np.flatnonzero(errors.min(axis=1) <= geo.site_radius))
        for run in sorted(runs, key=len, reverse=True):
            if len(run) >= 4 and np.linalg.norm(path[run[-1]]-path[run[0]]) >= .30:
                self.inner = stamp, path[run].copy(), ground[nearest[run]], sign
                self.anchor = stamp, path.copy(), sign
                return

    def registered_inner(self, result, stamp, geo, camera):
        if self.inner is None or not 0 < stamp-self.inner[0] <= 150_000_000:
            return
        move = result.get('_field_motion')
        if move is None:
            return
        seen, path, edge, sign = self.inner
        try:
            path, edge = move(path, seen), move(edge, seen)
        except ValueError:
            return
        xy = geo.projector.image(edge, camera)
        tangent = np.gradient(xy, axis=0)
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        norm = np.linalg.norm(normal, axis=1, keepdims=True)
        normal /= np.maximum(norm, 1e-9)
        mask = result['_field_mask']
        shift = np.arange(-8, 9)
        samples = np.rint(xy[:, None]+normal[:, None]*shift[None, :, None]).astype(int)
        x,y = samples.transpose(2,0,1)
        h,w = mask.shape
        in_view = ((x>=0)&(x<w)&(y>=0)&(y<h)).all(axis=1)
        ink = mask[y.clip(0,h-1), x.clip(0,w-1)] != 0
        first, last = np.argmax(ink, axis=1), len(shift)-1-np.argmax(ink[:, ::-1], axis=1)
        midpoint = (first+last)/2 + shift[0]
        supported = (in_view & (norm[:,0] > 0) & (first > 0) & (last < len(shift)-1)
                     & (ink.sum(axis=1) == last-first+1) & (abs(midpoint)<=4))
        pixels = xy+midpoint[:,None]*normal
        observed, valid = geo.projector.project(pixels, camera)
        delta = observed-edge
        center = path+delta
        limit = geo.cfg['single_observed_target_max_m']
        supported &= (valid & (np.linalg.norm(delta, axis=1) <= geo.site_radius)
                      & (np.linalg.norm(observed, axis=1)<=limit) & (np.linalg.norm(center, axis=1)<=limit))
        for run in contiguous(np.flatnonzero(supported)):
            for part in np.split(run, np.flatnonzero(np.diff(center[run,0])<=0)+1):
                curve = center[part]
                if (len(part)<4 or np.linalg.norm(curve[-1]-curve[0])<.30
                        or sign*unit(curve[-1]-curve[0])[1] <= .35):
                    continue
                if near_evidence(result['candidates'],curve,geo.site_width,geo.projector,camera,limit)['conflict']:
                    continue
                role = 'left' if sign < 0 else 'right'
                return curve, dict(observed_role=role, observation_mode='single_'+role,
                                   observed_id=None, observed_pixels=pixels[part].tolist(),
                                   lane_width_m=geo.site_width, width_radius_m=geo.site_radius,
                                   width_updated=False, reliable_forward_end_m=float(curve[-1,0]),
                                   selection='observed_island_turn', turn_evidence='registered_inner_paint')

    def update(self, result, stamp, geo, camera):
        self.diagnostic = {}
        self.reference.current_arm = None
        motion = result.get('_field_motion')
        mask = result.get('_field_mask')
        if self.anchor is None or motion is None or mask is None:
            return None
        source, history, sign = self.anchor
        try:
            reference = motion(history, source) if source != stamp else history
        except ValueError:
            reference = None
        if reference is None:
            self.arms = None
            self.confirmations = 0
            return None
        width = geo.site_width
        candidates = []
        prior = None
        if self.arms is not None and 0 < stamp-self.last_stamp <= 250_000_000:
            try:
                prior = [motion(edge, self.last_stamp) for edge in self.arms]
            except ValueError:
                pass
        if source != stamp and self.approach_pair is not None:
            seen, previous = self.approach_pair
            try:
                prior = [motion(edge, seen) for edge in previous] if seen != stamp else previous
            except ValueError:
                return None
        for pair in outline(mask, geo.projector, camera, geo.cfg['boundary_range_m']):
            chosen = pair[1] if sign < 0 else pair[0]
            other = pair[0] if sign < 0 else pair[1]
            circle = cap_circle(pair, geo.projector, camera, width, geo.site_radius)
            if circle is None:
                continue
            segments = list(portions(chosen, geo.projector, camera, width, circle, geo.site_radius))
            rival = list(portions(other, geo.projector, camera, width, circle, geo.site_radius))
            if not segments or not rival:
                continue
            both = [max(group, key=lambda p: len(p[0]))[0] for group in (segments, rival)]
            if any(np.linalg.norm(edge[-1]-edge[0]) < .5 for edge in both):
                continue
            if any(s*unit(edge[-1]-edge[0])[1] < .25 for edge,s in zip(both, (sign, -sign))):
                continue
            continued = prior is not None and all(
                match_arc(edge, old, .35, 25).sum() >= 8 for edge,old in zip(both,prior))
            # A distant end can be tracked before target range. Its selected arm
            # must extend in the direction of the incoming lane, with a visible
            # opposite arm. Do not use the turn sign of the measured wheels as intent.
            tangent = unit(reference[-1]-reference[0])
            if source != stamp and (not continued or self.approach_pair is None):
                continue
            if not continued:
                delta = both[0][0]-reference[-1]
                if (abs(delta @ np.array([-tangent[1], tangent[0]])) > width
                        or abs(delta @ tangent) > 1.5*width):
                    continue
            candidates.append((segments, rival, both, continued))
        if len(candidates) != 1:
            self.confirmations = 0
            self.arms = None
            return None
        segments, rival, self.arms, continued = candidates[0]
        self.confirmations = self.confirmations+1 if continued else 1
        self.last_stamp = stamp
        self.diagnostic = dict(confirmations=self.confirmations, sign=sign,
                               arms=[edge[::max(1,len(edge)//18)].tolist() for edge in self.arms])
        if self.confirmations < 3:
            return None
        if source == stamp or self.approach_pair is not None and continued:
            self.approach_pair = stamp, self.arms
        if self.approach_pair is None or not continued:
            return None
        if any(any(np.linalg.norm(line[s[-1]]-line[s[0]]) >= .30
                   for s in contiguous(np.flatnonzero(good & match_arc(line, reference, .35, 45))) if len(s)>1)
               for _,line,good,_ in rival):
            return None
        if source==stamp:
            self.reference.prepare(stamp,geo.epoch,reference,segments,rival,self.arms,sign,geo)
        self.reference.current_arm = (stamp,segments,sign,geo,camera,result)
        cap = geo.cfg['single_observed_target_max_m']
        historical = []
        for seen, path in self.outer_arcs:
            try:
                moved = motion(path, seen) if seen != stamp else path
            except ValueError:
                continue
            historical.append((seen, moved))
        options=[]
        for edge, center, good, pixels in segments:
            joint = match_arc(center, reference, geo.cfg['center_agreement_m']+geo.site_radius, 55)
            near_target = good & joint & (np.linalg.norm(center, axis=1) <= cap)
            edge_range = np.linalg.norm(edge, axis=1)
            # Preserve the one-side 7 m limit. The mixed estimate has two
            # independent observations: fresh island paint and the opposite
            # edge previously measured inside 7 m. Clip it to their finite
            # common arc. Distant paint alone cannot produce a driving point.
            supports = [(near_target & (edge_range <= cap), None)]
            measured = []
            for seen, outside in historical:
                same_width = opposite_paint(edge, center, sign, outside, width,
                                            geo.cfg['width_change_max_m']+geo.site_radius)
                measured.append((seen, same_width))
            if len(measured) >= 2:
                votes = np.sum([valid for _, valid in measured], axis=0)
                # Opposite paint fixes the branch identity at the intersection.
                # Beyond that overlap, use only connected *current* paint within
                # one overlap length and the calibrated width uncertainty.
                eligible = near_target & (edge_range <= cap+width/2)
                arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(center, axis=0), axis=1))]
                for pin in contiguous(np.flatnonzero(eligible & (votes>=2))):
                    if len(pin)<4:
                        continue
                    length = arc[pin[-1]]-arc[pin[0]]
                    if length < geo.site_radius/2:
                        continue
                    extension = min(length, geo.site_radius)
                    verified = eligible & (arc>=arc[pin[0]]-extension) & (arc<=arc[pin[-1]]+extension)
                    oldest = min(seen for seen,valid in measured if np.any(valid[pin]))
                    supports.append((verified, oldest))
            for visible, seen in supports:
                for run in contiguous(np.flatnonzero(visible)):
                    # Use directed arc length around the tip. At a shallow apex
                    # the x coordinate can be constant even as the car turns.
                    step = np.diff(center[run], axis=0)
                    fold = (sign*step[:,1] <= 0) | (step[:,0] < -.20*np.linalg.norm(step, axis=1))
                    for part in np.split(run, np.flatnonzero(fold)+1):
                        if len(part)<4 or np.linalg.norm(center[part[-1]]-center[part[0]]) < .30:
                            continue
                        if sign*center[part[0], 1] <= 0 or sign*(center[part[-1],1]-center[part[0],1]) <= 0:
                            continue
                        path = center[part]
                        if near_evidence(result['candidates'], path, width, geo.projector, camera, cap)['conflict']:
                            continue
                        role = 'left' if sign < 0 else 'right'
                        radius=float(max(edge_range[part]))
                        mode = 'single_' + role
                        meta=dict(observed_role=role, observation_mode=mode,
                                          observed_id=None, observed_pixels=pixels[part].tolist(),
                                          lane_width_m=width, width_radius_m=geo.site_radius, width_updated=False,
                                          selection='observed_island_turn', turn_evidence='motion_matched_island',
                                          opposite_observation_ns=seen, reliable_forward_end_m=float(path[-1,0]))
                        options.append((path,meta,radius))
        if not options:
            return None
        option=options[0]
        if self.reference.cursor is not None:
            seen,last,role=self.reference.cursor
            if role==option[1]['observed_role'] and 0<stamp-seen<=150_000_000:
                try:
                    old=motion(last,seen)
                except ValueError:
                    pass
                else:
                    from .geometry import pursuit_target
                    option=min(options,key=lambda item:np.linalg.norm(pursuit_target(item[0],geo.cfg['lookahead_m'])-old[0]))
        path,meta,radius=option
        self.diagnostic.update(used=True,opposite_observation_ns=meta['opposite_observation_ns'],boundary_range_m=radius)
        return path,meta
