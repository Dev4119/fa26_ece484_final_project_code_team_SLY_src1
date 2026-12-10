"""Reidentify the outside driving lane at a rounded, painted island end."""
from collections import deque
import math

import cv2
import numpy as np

from .geometry import smooth_boundary
from .handoff import near_evidence
from .observed_corridor import agreement


class IslandTurn:
    def __init__(self):
        self.approach = deque(maxlen=8)
        self.track = None
        self.last_frame = None
        self.border = None

    def observe_lane(self, path, stamp):
        self.track = None
        self.last_frame = stamp
        if self.approach and stamp-self.approach[-1][0] > 150_000_000:
            self.approach.clear()
        delta = path[-1] - path[0]
        angle = math.atan2(delta[1], delta[0])
        # Both the measured path position and its tangent must favor this exit.
        side = int(np.sign(angle)) if abs(angle) >= math.radians(18) and angle*path[0,1] > 0 else 0
        self.approach.append((stamp, side))

    def remember_border(self, result, meta, stamp):
        """Remember a signed, near, image-clipped stripe from a valid turning path."""
        self.border = None
        if (len(self.approach) < 3 or not self.approach[-1][1]
                or len({side for _, side in self.approach}) != 1):
            return
        role = {'single_right':'right', 'single_left':'left'}.get(meta.get('observation_mode'))
        mask = result.get('_field_mask')
        key = meta.get('observed_id')
        if mask is None or role is None:
            return
        for line in result['candidates']:
            if line['id'] != key:
                continue
            pts = np.asarray(line['points'], dtype=float)
            margin = mask.shape[1]*.06
            at_edge = pts[:,0] >= mask.shape[1]-margin if role == 'right' else pts[:,0] <= margin
            near = pts[at_edge & (pts[:,1] >= .8*mask.shape[0])]
            if len(near) >= 4 and np.ptp(near[:,1]) >= 12:
                self.border = stamp, role, key, near
            return

    def follow_border(self, result, stamp, camera, geometry, mask):
        """Match the current clipped stripe to the last signed stripe on shared rows."""
        prior, self.border = self.border, None
        if prior is None or not 0 < stamp-prior[0] <= 150_000_000:
            return None
        _, role, key, old = prior
        h,w = mask.shape
        pad = int(np.ceil(w*.08))
        x0 = w-pad if role=='right' else 0
        y0 = int(.78*h)
        crop = mask[y0:,x0:x0+pad]
        n, labels, stats, _ = cv2.connectedComponentsWithStats((crop>0).astype('uint8'))
        old = old[np.argsort(old[:,1])]
        matches = []
        for label in range(1,n):
            x,y,ww,hh,count = stats[label]
            if count < 24 or not (x+ww == pad if role=='right' else x == 0):
                continue
            stripe = []
            for row in range(y,y+hh):
                cols = np.flatnonzero(labels[row]==label)
                if len(cols)<3 or cols[0]==0 or cols[-1]==pad-1:
                    continue
                if cols[-1]-cols[0]+1 != len(cols):
                    break
                stripe.append((x0+(cols[0]+cols[-1])*.5,y0+row))
            else:
                if len(stripe)<8:
                    continue
                pts=np.asarray(stripe)
                both=pts[(pts[:,1]>=old[0,1]) & (pts[:,1]<=old[-1,1])]
                if len(both)<6 or np.ptp(both[:,1])<8:
                    continue
                diff=both[:,0]-np.interp(both[:,1],old[:,1],old[:,0])
                if np.max(np.abs(diff))<=12 and abs(diff[-1]-diff[0])<=.28*np.ptp(both[:,1]):
                    matches.append(pts)
        if len(matches)!=1:
            return None
        pixels=matches[0][::-1]
        self.border=stamp,role,key,pixels
        # A fresh match can sustain the incoming turn identity without authorizing
        # a target beyond the visible stripe or extending a cached path.
        ground, valid = geometry.projector.project(pixels, camera)
        if not valid.all() or not self.approach:
            return None
        direction = self.approach[-1][1]
        delta = ground[-1] - ground[0]
        if delta[0] <= 0 or direction * delta[1] < .2 * np.linalg.norm(delta):
            self.border = None
            return None
        self.approach.append((stamp, direction))
        try:
            edge,tangent=smooth_boundary(ground)
        except ValueError:
            return None
        side=1 if role=='right' else -1
        return self.path_on_paint(result,camera,geometry,key,role,side,edge,tangent,pixels,
                                  'clipped_signed_edge', precise=True)

    @staticmethod
    def connected_cap(mask, a, b):
        # Both arms must join across the visible end. Restrict the connectivity
        # search to their tips so a distant intersection cannot join two lanes.
        a, b = sorted((np.rint(a).astype(int), np.rint(b).astype(int)), key=lambda q:q[0])
        if b[0]-a[0] < 6:
            return False
        y = max(0, min(a[1], b[1])-5)
        x = max(0, a[0]-4)
        patch = mask[y:min(mask.shape[0],max(a[1],b[1])+36), x:b[0]+5]
        if patch.size == 0:
            return False
        _, labels = cv2.connectedComponents((patch>0).astype('uint8'), connectivity=8)
        def at_tip(p):
            row, col = p[1]-y, p[0]-x
            return set(np.unique(labels[max(0,row-2):row+3,max(0,col-2):col+3])) - {0}
        return bool(at_tip(a) & at_tip(b))

    @staticmethod
    def trace_near_tip(pixels, mask):
        """Follow contiguous raw mask runs toward the camera, stopping at a fork."""
        x, y = pixels[0]
        ahead = next((q for q in pixels if y-q[1] >= 4), None)
        if ahead is None:
            return pixels
        slope = (x-ahead[0])/(y-ahead[1])
        if abs(slope)>4:
            return pixels
        extra = []
        for row in range(int(y)+1, mask.shape[0]):
            expect = x + slope*(row-y)
            pad = 18
            lo = max(0, int(expect)-pad)
            hi = min(mask.shape[1], int(expect)+pad+1)
            if hi<=lo:
                break
            hits = np.flatnonzero(mask[row,lo:hi])+lo
            runs = np.split(hits, np.flatnonzero(np.diff(hits)>1)+1)
            nearby = [run for run in runs if len(run) and run[0]-2 <= expect <= run[-1]+2]
            if len(nearby)!=1:
                break
            run = nearby[0]
            if len(run)>24 or run[0]==lo or run[-1]==hi-1:
                break
            mid = (run[0]+run[-1])/2
            if abs(mid-expect)>4 or (extra and abs(mid-x)>5):
                break
            extra.append((mid,row))
            if len(extra)>=5:
                slope = (mid-extra[-5][0])/4
            x,y = mid,row
        return np.vstack((extra[::-1],pixels)) if extra else pixels

    def recover(self, result, stamp, camera, geometry, mask):
        if self.last_frame is not None and not 0 < stamp-self.last_frame <= 250_000_000:
            self.track = None
            self.approach.clear()
        self.last_frame = stamp
        prior = self.track
        if prior and stamp-prior[0] > 150_000_000:
            prior = self.track = None
        if prior is None:
            if (len(self.approach) < 3 or stamp-self.approach[-1][0] > 2_000_000_000
                    or len({side for _,side in self.approach}) != 1 or not self.approach[-1][1]):
                return None
        turn = prior[1] if prior else self.approach[-1][1]
        width = geometry.site_width
        role = 'left' if turn < 0 else 'right'
        tolerance = geometry.cfg['center_agreement_m']
        curves = self.observed_curves(result['candidates'], mask, camera, geometry)
        possible = []
        for key, p, tangent, tip in curves:
            delta = p[-1]-p[0]
            connected = any(
                key != other and turn*delta[1] > .6 and turn*(q[-1,1]-q[0,1]) < -.6
                and turn*(p[0,1]-q[0,1]) > 0
                and abs(p[0,0]-q[0,0]) < .6 and abs(p[0,1]-q[0,1]) < width
                and self.connected_cap(mask,tip[0],other_tip[0])
                for other,q,_,other_tip in curves)
            continued = prior is not None and any(agreement(p,old,tolerance) is True or agreement(old,p,tolerance) is True
                                                  for old in prior[2])
            if not (connected or continued):
                continue
            if prior and not continued:
                continue
            possible.append((key,p,tangent,connected,tip))
        if not possible:
            return None
        key, edge, tangent, joined, pixels = min(possible,key=lambda v: (np.linalg.norm(v[1][0]),
                                                                   -np.linalg.norm(v[1][-1]-v[1][0])))
        if any(other != key and (agreement(p,edge,tolerance) is False or agreement(edge,p,tolerance) is False)
               for other,p,_,_,_ in possible):
            return None
        # Only an observed connected end can establish the role. Maintain it
        # by matching fresh paint across successive frames, including ID changes.
        count = prior[3]+1 if prior else 1
        self.track = stamp, turn, [p for _,p,_,_,_ in possible], count
        if count < 3:
            return None
        extended = self.trace_near_tip(pixels, mask)
        if len(extended)>len(pixels):
            ground, valid = geometry.projector.project(extended,camera)
            usable = valid & (ground[:,0] <= geometry.cfg['boundary_range_m'])
            stop = next((i for i,ok in enumerate(usable) if not ok),len(ground))
            try:
                extended_edge, normals = smooth_boundary(ground[:stop])
                if np.all(np.diff(extended_edge[:,0]) >= -.04):
                    edge, tangent, pixels = extended_edge, normals, extended[:stop]
            except ValueError:
                pass
        source = 'connected_end' if joined else 'tracked_paint'
        original = self.path_on_paint(result, camera, geometry, key, role, turn, edge, tangent, pixels, source)
        if original is not None:
            return original
        # At the rounded end the stripe can occupy many columns in a single row.
        # Stay on the tracked arm, tracing in its nearward direction only.
        measured = self.follow_columns(pixels, mask)
        if measured is None:
            return self.path_on_paint(result,camera,geometry,key,role,turn,edge,tangent,pixels,
                                      'tracked_cap_tip', precise=True)
        ground, valid = geometry.projector.project(measured, camera)
        if not valid.all():
            return None
        try:
            edge, tangent = smooth_boundary(ground)
        except ValueError:
            return None
        return self.path_on_paint(result, camera, geometry, key, role, turn, edge, tangent,
                                  measured, 'tracked_cap_columns', precise=True)

    @staticmethod
    def follow_columns(pixels, mask):
        """Trace shallow paint to the closest visible part, stopping before the opposite arm."""
        x, y = pixels[0]
        far = next((q for q in pixels if np.linalg.norm(q - pixels[0]) >= 10), None)
        if far is None or abs(far[0]-x) < 7:
            return None
        step = 1 if x > far[0] else -1
        slope = (y-far[1])/abs(x-far[0])
        if not -.05 <= slope <= 1.25:
            return None
        extra = []
        nearest_row = y
        for col in range(round(x)+step, mask.shape[1] if step>0 else -1, step):
            expect = y+slope
            low, high = max(0, round(expect)-12), min(mask.shape[0], round(expect)+13)
            hits = np.flatnonzero(mask[low:high,col])+low
            runs = np.split(hits,np.flatnonzero(np.diff(hits)>1)+1)
            choices = [r for r in runs if len(r) and r[0]-2 <= expect <= r[-1]+2]
            if len(choices)!=1:
                break
            run = choices[0]
            if run[0]==low or run[-1]==high-1 or len(run)>16:
                break
            mid = (run[0]+run[-1])*.5
            if abs(mid-expect)>2.5 or mid < nearest_row-1:
                break
            nearest_row = max(nearest_row,mid)
            extra.append((col,mid))
            if len(extra)>=6:
                slope=(mid-extra[-6][1])/5
            y=mid
        if len(extra)<5:
            return None
        # Locate the visible apex before the other arm recedes.
        heights = np.asarray(extra)[:,1]
        # The flat top of a rasterized arc has no unique extremum. Use the
        # middle of its contiguous plateau, avoiding either outgoing branch.
        peak = int(np.argmax(heights))
        lo = hi = peak
        while lo > 0 and heights[lo-1] >= heights[peak]-.5:
            lo -= 1
        while hi+1 < len(heights) and heights[hi+1] >= heights[peak]-.5:
            hi += 1
        closest = (lo+hi)//2
        if closest < 4:
            return None
        return np.vstack((extra[:closest+1][::-1],pixels))

    @staticmethod
    def path_on_paint(result, camera, geometry, key, role, turn, edge, tangent, pixels, source, precise=False):
        width = geometry.site_width
        center = edge + turn*width/2*np.column_stack((-tangent[:,1], tangent[:,0]))
        if precise:
            # Interpolate only along the measured segments before clipping at the
            # support radius, so the boundary of the circle is not rounded to a knot.
            arc = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(edge,axis=0),axis=1))]
            if arc[-1] < .30:
                return None
            samples = np.linspace(0.,arc[-1],1+int(np.ceil(arc[-1]/.035)))
            edge,center = [np.column_stack([np.interp(samples,arc,curve[:,k]) for k in (0,1)])
                           for curve in (edge,center)]
        radius = np.linalg.norm(center,axis=1)
        cap = geometry.cfg['single_observed_target_max_m']
        inside = (radius<=cap) & (np.linalg.norm(edge,axis=1)<=cap)
        indices = np.flatnonzero(inside)
        breaks = np.diff(indices)!=1
        if precise:
            # Local normal offsets can fold at a tight apex. Keep only a
            # contiguous, forward-directed arc with measured support throughout.
            breaks |= np.diff(center[indices,0]) <= 0
        for run in np.split(indices,np.flatnonzero(breaks)+1):
            path = center[run]
            if len(path) < 4 or np.any(np.diff(path[:,0]) <= 0) or np.linalg.norm(path[-1]-path[0]) < .30:
                continue
            if source.startswith('tracked_cap') and turn*(path[-1,1]-path[0,1]) <= 0:
                continue
            observations = [*result['candidates'], dict(id=key,score=1.,points=pixels)]
            evidence = near_evidence(observations,path,width,geometry.projector,camera,cap)
            if evidence['conflict'] or not any(m['id']==key and m['side']==role for m in evidence['matches']):
                continue
            return path, dict(observation_mode='single_'+role, observed_id=key, observed_role=role,
                              observed_pixels=pixels.tolist(), lane_width_m=width, width_updated=False, width_radius_m=geometry.site_radius,
                              reliable_forward_end_m=float(path[-1,0]), selection='observed_island_turn',
                              turn_evidence=source)
        return None


    @staticmethod
    def observed_curves(candidates, mask, camera, geometry):
        curves = []
        paint = cv2.dilate(mask, np.ones((3,3),np.uint8))
        for line in candidates:
            if line['score'] < .7:
                continue
            # Trace the fitted stripe at pixel resolution. Keep only continuous
            # observed paint, including on shallow arcs crossing few image rows.
            pixels = np.asarray(line['points'], float)
            if len(pixels) < 4:
                continue
            distance = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(pixels,axis=0),axis=1))]
            if distance[-1] < 12:
                continue
            samples = np.linspace(0.,distance[-1],1+int(np.ceil(distance[-1])))
            pixels = np.column_stack([np.interp(samples,distance,pixels[:,i]) for i in (0,1)])
            xy = np.rint(pixels).astype(int)
            good = ((xy[:,0]>=0)&(xy[:,0]<mask.shape[1])&
                    (xy[:,1]>=0)&(xy[:,1]<mask.shape[0]))
            good[good] &= paint[xy[good,1],xy[good,0]] != 0
            index = np.flatnonzero(good)
            for piece in np.split(index,np.flatnonzero(np.diff(index)!=1)+1):
                if len(piece) < 12:
                    continue
                pts = pixels[piece]
                if pts[0,1] < pts[-1,1]:
                    pts = pts[::-1]
                edge, valid = geometry.projector.project(pts,camera)
                end = next((i for i,q in enumerate(edge) if not valid[i] or q[0]>geometry.cfg['boundary_range_m']),len(edge))
                if end < 4:
                    continue
                try:
                    p, tangent = smooth_boundary(edge[:end])
                except ValueError:
                    continue
                if np.any(np.diff(p[:,0]) < -.04):
                    continue
                curves.append((line['id'], p, tangent, pts))
        return curves
