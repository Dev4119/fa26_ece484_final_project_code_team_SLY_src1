"""GEM07 path selection using only measured, identity-supported near segments."""
import copy
import numpy as np

from .geometry import CorridorGeometry
from .handoff import near_evidence, relative_to_path
from .real_corridor import QualityCorridor, near_width_observations


SUPPORT_FAILURES = frozenset({
    'NO_RELIABLE_SINGLE_BOUNDARY', 'NO_SUPPORTED_EGO_PAIR', 'CENTER_SUPPORT_TOO_SHORT',
    'WIDTH_SUPPORT_TOO_SHORT', 'BOUNDARY_SUPPORT_TOO_SHORT', 'BOUNDARY_OBSERVATION_GAP',
    'BOUNDARY_ASSOCIATION_UNVERIFIED', 'REACQUIRING_CORRIDOR', 'SINGLE_UNCERTAINTY_LIMIT',
    'WIDTH_OBSERVATION_TOO_SHORT', 'INITIALIZING_METRIC_WIDTH', 'INITIALIZING_CORRIDOR',
    'TARGET_OUTSIDE_7M', 'CORRIDOR_LOST_REARM_REQUIRED','NEW_PAIR_OUTSIDE_HEADING',
})


def agreement(a, b, tolerance):
    """Compare shared near arc including its direction; None means no overlap."""
    good, lateral = relative_to_path(a,b)
    shared = a[good]
    if len(shared)<4 or np.linalg.norm(shared[-1]-shared[0]) < .3:
        return None
    distance = np.linalg.norm(b[:,None,:]-shared[[0,-1]],axis=2)
    start,end = distance.argmin(axis=0)
    if end <= start:
        return None
    u,v = shared[-1]-shared[0], b[end]-b[start]
    norm = np.linalg.norm(u)*np.linalg.norm(v)
    if norm < .01:
        return None
    return bool(np.percentile(abs(lateral[good]),90)<=tolerance and u@v/norm>=np.cos(np.radians(18)))


class ObservedCorridor(QualityCorridor):
    def reset(self):
        super().reset()
        self.epoch = getattr(self,'epoch',-1)+1
        self.pair_witness = None
        self.last_choice = None
        self.previous_path = None
        self.previous_path_stamp = None
        self.last_candidates = {}
        self.need_ego_pair = False

    def lost_both(self,stamp,memory_s):
        return bool(self.ids) and all(
            (stamp-self.observed.get(i,(0,None))[0])*1e-9>memory_s for i in self.ids.values())

    def start_reacquisition(self):
        self.reset()
        self.need_ego_pair=True

    def compute(self,result,stamp,camera):
        old = copy.deepcopy(self)
        reason = None
        base = None
        try:
            base = super().compute(result,stamp,camera)
        except ValueError as error:
            reason = str(error)
            if reason == 'CONTROL_TIME_DISCONTINUITY':
                raise
        # Evaluate candidates from the trusted entry state. A rejected trial
        # must never commit half-updated roles or renew a width measurement.
        tracks = self.current_tracks
        by = {b['id']:b for b in result.get('candidates',())}
        verified_return = self.reassociated if reason=='SINGLE_UNCERTAINTY_LIMIT' else None
        if reason and old.ids:
            old.current_tracks = tracks
            old.input_stamp = stamp
            self.__dict__.update(old.__dict__.copy())
            if verified_return and len(verified_return)==2 and len(set(verified_return)&set(old.ids.values()))==1:
                # reassociate() independently confirmed the new edge against the
                # same-role anchor and observed width. Path uncertainty can still
                # withhold a target; it must not erase a verified identity.
                self.ids=dict(zip(('left','right'),verified_return))
        recovered=False
        try:
            try:
                points,extra = self.choose(result,stamp,camera,old,by,base,reason)
                self.pair_witness=None
            except ValueError as rejection:
                if str(rejection) not in SUPPORT_FAILURES | {'REACQUISITION_WIDTH_CONFLICT','REACQUISITION_IDENTITY_CONFLICT'}:
                    raise
                recovery=self.observed_return(result,stamp,camera,old,by)
                if recovery is None:
                    raise
                points,extra=recovery
                recovered=True
            if old.need_ego_pair:
                near = points[0]
                further = next((p for p in points[1:] if p[0]-near[0]>=.4),None)
                if (further is None or extra['observation_mode'].startswith('single') or abs(near[1])>.7
                        or abs(np.arctan2(further[1]-near[1],further[0]-near[0]))>np.radians(18)):
                    self.start_reacquisition()
                    self.epoch=old.epoch
                    raise ValueError('NEW_PAIR_OUTSIDE_HEADING')
                self.need_ego_pair=False
            align = result.get('_align_previous')
            if align and old.previous_path is not None and (extra['observation_mode'] != old.last_choice or self.ids != old.ids):
                ref = align(old.previous_path,old.previous_path_stamp)
                cap = self.cfg['single_observed_target_max_m']
                if ref is not None:
                    prefix = points[np.linalg.norm(points,axis=1)<=cap]
                    ref = ref[np.linalg.norm(ref,axis=1)<=cap]
                    if len(prefix)>=4 and len(ref)>=2 and agreement(prefix,ref,self.cfg['center_agreement_m']) is False:
                        raise ValueError('CENTER_TEMPORAL_DISAGREEMENT')
            self.validate_selected_path(result, points, extra, camera)
            self.previous_path = points.copy()
            self.previous_path_stamp = stamp
            self.last_choice = extra['observation_mode']
            return points,extra
        except ValueError:
            if old.ids and (reason is None or recovered):
                # A provisional pair rejected by the near or temporal check
                # cannot update the trusted lane width or boundary roles.
                self.__dict__.update(old.__dict__.copy())
                self.current_tracks=tracks
                self.input_stamp=stamp
            raise
        finally:
            self.last_stamp = stamp
            # Keep actual pixels from confirmed tracks, even on a rejected
            # frame. Their presence alone never renews width or path history.
            for identity in self.ids.values():
                if identity in by:
                    self.observed[identity] = stamp,np.asarray(by[identity]['points'])

    def validate_selected_path(self, result, points, meta, camera):
        """Optional site topology check, including paths from reacquisition."""

    def observed_return(self,result,stamp,camera,old,by):
        """Recover a role from a signed temporal match or an observed opposite edge."""
        previous=old.pair_witness
        self.pair_witness=None
        roles={v:k for k,v in old.ids.items()}
        joined=result.get('_paint_groups')
        groups=joined(roles) if joined and len(by)>1 else []
        groups=[g for g in groups if g['joins']]
        self.last_candidates['paint_groups']=[g['source_ids'] for g in groups]
        if not old.widths or not old.ids or old.need_ego_pair:
            return None
        cap=self.cfg['single_observed_target_max_m']
        width=old.lane_width(old.widths)
        retired=result.get('_retired_roles',{})
        align=result.get('_align_confirmed',result.get('_align_previous'))
        ref=align(old.previous_path,old.previous_path_stamp) if align and old.previous_path is not None else None
        if ref is not None:
            evidence=near_evidence(by.values(),ref,width,self.projector,camera,cap)
            matches={m['id']:m['side'] for m in evidence['matches']} if not evidence['conflict'] else {}
            for g in groups:
                # A raw-paint bridge can transfer a unique signed role within this
                # image. It never creates ground support for a pursuit target.
                signs={matches[i] for i in g['source_ids'] if i in matches}
                if len(signs)==1:
                    matches.update(dict.fromkeys(g['source_ids'],next(iter(signs))))
            trials=[]
            for identity,side in matches.items():
                if identity in roles or self.current_tracks.get(identity,{}).get('count',0)<3:
                    continue
                if retired.get(identity,side)!=side:
                    continue
                trial=copy.deepcopy(old)
                trial.ids={side:identity}
                single=dict(result,selected=[],vision_valid=False,pairs=[],reason='NO_SUPPORTED_EGO_PAIR')
                try:
                    pts,meta=CorridorGeometry.compute(trial,single,stamp,camera)
                except ValueError:
                    continue
                prefix=pts[np.linalg.norm(pts,axis=1)<=cap]
                if len(prefix)<4 or agreement(prefix,ref,self.cfg['center_agreement_m']) is not True:
                    continue
                if near_evidence(by.values(),pts,width,self.projector,camera,cap)['conflict']:
                    continue
                trials.append((identity,side,pts,meta))
            if len(trials)==1:
                identity,side,pts,meta=trials[0]
                self.ids=dict(old.ids,**{side:identity})
                self.single_travel_bound=meta['single_distance_bound_m']
                meta.update(selection='registered_observed_role',width_updated=False)
                return pts,meta
        # A returning edge may first be seen further along a curve than the
        # near anchor. Measure normals on their common paint before updating
        # identity. Never accept an adjacent lane sharing an edge in reverse.
        choices=[]
        for anchor,side in roles.items():
            if anchor not in by or self.current_tracks.get(anchor,{}).get('count',0)<3:
                continue
            previous_pixels=old.observed.get(anchor)
            if previous_pixels is None or not 0 < stamp-previous_pixels[0] <= 150_000_000:
                continue
            try:
                old.continuity(by[anchor],stamp)
            except ValueError:
                continue
            other='right' if side=='left' else 'left'
            for identity,b in by.items():
                if identity==anchor or roles.get(identity,other)!=other or retired.get(identity,other)!=other:
                    continue
                if min(by[anchor]['score'],b['score'])<.7 or self.current_tracks.get(identity,{}).get('count',0)<3:
                    continue
                ids={side:anchor,other:identity}
                if any(choice[0]==ids for choice in choices):
                    continue
                try:
                    sides={k:self.boundary(by[i]['points'],camera) for k,i in ids.items()}
                    if min(np.linalg.norm(sides[side],axis=1))>cap:
                        continue
                    values,arcs,_=near_width_observations(sides['left'],sides['right'],2*self.cfg['width_min_arc_m'])
                except ValueError:
                    continue
                if len(values)<6 or min(arcs)<self.cfg['width_min_arc_m']:
                    continue
                w=float(np.median(values));mad=float(np.median(abs(values-w)))
                if abs(w-width)>self.cfg['width_change_max_m'] or mad>self.cfg['width_mad_max_m']:
                    continue
                choices.append((ids,w,mad))
        if len(choices)!=1:
            return None
        ids,w,mad=choices[0]
        n=1
        if previous and previous[0]==ids and 0<stamp-previous[1]<=150_000_000 and abs(w-previous[3])<.12:
            n=previous[2]+1
        self.pair_witness=(ids,stamp,n,w)
        if n<3:
            return None
        # Width was physically measured on both sides on three distinct
        # frames. Preserve uncertainty about the historical lane width.
        trial=copy.deepcopy(old)
        trial.ids=ids.copy()
        trial.widths=(old.widths+[w])[-self.cfg['width_history_frames']:]
        estimate=trial.lane_width(trial.widths)
        trial.width_radius=max(old.width_radius or self.cfg['width_radius_floor_m'],2.5*mad,abs(w-estimate))
        trial.last_dual=stamp
        trial.single_travel_bound=0.
        proposals=[]
        for side,identity in ids.items():
            side_trial=copy.copy(trial)
            side_trial.ids={side:identity}
            single=dict(result,vision_valid=False,selected=[],pairs=[],reason='NO_SUPPORTED_EGO_PAIR')
            try:
                pts,meta=CorridorGeometry.compute(side_trial,single,stamp,camera)
            except ValueError:
                continue
            inside=pts[np.linalg.norm(pts,axis=1)<=cap]
            if len(inside)<4 or np.linalg.norm(inside[-1]-inside[0])<.3:
                continue
            if near_evidence(by.values(),pts,estimate,self.projector,camera,cap)['conflict']:
                continue
            if ref is not None and agreement(inside,ref,self.cfg['center_agreement_m']) is False:
                continue
            proposals.append((pts,meta))
        if not proposals:
            return None
        if len(proposals)==2 and agreement(proposals[0][0],proposals[1][0],self.cfg['center_agreement_m']) is not True:
            return None
        pts,meta=min(proposals,key=lambda p:np.linalg.norm(p[0][0]))
        self.ids=ids
        self.widths,self.width_radius,self.last_dual=trial.widths,trial.width_radius,stamp
        self.single_travel_bound=meta['single_distance_bound_m']
        meta.update(width_updated=True,selection='observed_opposite_return')
        return pts,meta

    def resolve_conflicting_offers(self, result, stamp, camera, old, by, offers):
        return None

    def choose(self,result,stamp,camera,old,by,base,reason):
        cap = self.cfg['single_observed_target_max_m']
        tolerance = self.cfg['center_agreement_m']
        self.last_candidates = {}
        def near(points):
            radii = np.linalg.norm(points,axis=1)
            end = next((i for i,r in enumerate(radii) if r>cap),len(points))
            return points[:end]
        if base is not None:
            # The PP formula selects the first point if it lies beyond the desired circle.
            if np.linalg.norm(base[0][0])>cap:
                base,reason = None,'TARGET_OUTSIDE_7M'
            else:
                self.last_candidates['base'] = base[1]['observation_mode']
        if not old.ids or not old.widths:
            if base is None:
                raise ValueError(reason)
            return base
        eligible = reason is None or reason in SUPPORT_FAILURES or reason in {
            'WIDTH_CHANGED','WIDTH_INCONSISTENT','CENTER_DISAGREEMENT','REACQUISITION_WIDTH_CONFLICT',
            'REACQUISITION_IDENTITY_CONFLICT','AMBIGUOUS_CORRIDOR','SINGLE_CORRIDOR_CONTRADICTION'}
        if not eligible:
            raise ValueError(reason)
        width = old.lane_width(old.widths)
        offers = []
        for index,role in enumerate(('left','right')):
            identity=old.ids.get(role)
            b = by.get(identity)
            if b is None or self.current_tracks.get(identity,{}).get('count',0)<3:
                continue
            if any(identity in pair['ids'] and pair['ids'][index]!=identity for pair in result.get('pairs',())):
                continue
            # Isolate only the role being tested. All other current stripes
            # remain in the geometric contradiction check.
            trial = copy.copy(old)
            trial.ids = {role:identity}
            single = dict(result,vision_valid=False,reason='NO_SUPPORTED_EGO_PAIR',selected=[],pairs=[])
            try:
                p,meta = CorridorGeometry.compute(trial,single,stamp,camera)
                prefix = near(p)
                if len(prefix)<4:
                    continue
                arc = float(np.linalg.norm(np.diff(prefix,axis=0),axis=1).sum())
                knots=np.asarray(b.get('knots',()),float)
                if len(knots)<2:
                    continue
                ground,valid=self.projector.project(knots,camera)
                axis=0 if b.get('scan_axis')=='column' else 1
                valid &= np.linalg.norm(ground,axis=1)<=cap
                adjacent=valid[:-1]&valid[1:]&(abs(np.diff(knots[:,axis]))<=6.001)
                lengths=np.where(adjacent,np.linalg.norm(np.diff(ground,axis=0),axis=1),0.)
                # Measure a single uninterrupted observed paint run. Never sum
                # the gap between two unconnected pieces of a white stripe.
                runs=np.split(lengths,np.flatnonzero(~adjacent)+1)
                arc=min(arc,max((sum(run) for run in runs),default=0.))
                if arc<.3:
                    continue
                evidence = near_evidence(by.values(),p,width,self.projector,camera,cap)
                if evidence['conflict'] or not any(m['id']==identity and m['side']==role for m in evidence['matches']):
                    continue
            except ValueError:
                continue
            self.last_candidates[role] = dict(id=identity,near_m=float(np.linalg.norm(p[0])),arc_m=arc)
            offers.append((role,p,meta,arc))
        base_near = near(base[0]) if base else None
        if base is not None and near_evidence(by.values(),base[0],base[1]['lane_width_m'],
                                              self.projector,camera,cap)['conflict']:
            resolved = self.resolve_conflicting_offers(result,stamp,camera,old,by,offers)
            if resolved is None:
                raise ValueError('CURRENT_NEAR_CORRIDOR_CONFLICT')
            return resolved
        if base is None and reason in ('REACQUISITION_WIDTH_CONFLICT','REACQUISITION_IDENTITY_CONFLICT','AMBIGUOUS_CORRIDOR'):
            resolved = self.resolve_conflicting_offers(result,stamp,camera,old,by,offers)
            if resolved is not None:
                return resolved
        if not offers:
            if base is None:
                raise ValueError(reason)
            return base
        # Rank by actual target support and continuous near length. Hysteresis
        # favours the last accepted side when differences are below fit tolerance.
        offers.sort(key=lambda o:(round(np.linalg.norm(o[1][0])/tolerance),
                                   -round(o[3]/tolerance), 'single_'+o[0]!=old.last_choice))
        role,points,meta,arc = offers[0]
        if len(offers)>1:
            shared = agreement(near(points),near(offers[1][1]),tolerance)
            if shared is False:
                if base is None:
                    resolved = self.resolve_conflicting_offers(result,stamp,camera,old,by,offers)
                    if resolved is None:
                        raise ValueError('CURRENT_NEAR_CORRIDOR_CONFLICT')
                    return resolved
                return base
            if shared is None and np.linalg.norm(points[-1])+tolerance>=np.linalg.norm(offers[1][1][0]):
                if base is None:
                    raise ValueError(reason)
                return base
        if base is not None:
            if base[1].get('observed_id')==meta['observed_id']:
                return base
            base_arc = float(np.linalg.norm(np.diff(base_near,axis=0),axis=1).sum())
            gap = np.linalg.norm(base[0][0])-np.linalg.norm(points[0])
            agrees = agreement(near(points),base_near,tolerance) if len(base_near)>1 else None
            # A valid pair wins a tie; a previously selected, agreeing side
            # needs less extra support to persist than a new side needs to win.
            margin = tolerance if old.last_choice=='single_'+role else 2*tolerance
            if agrees is False or (gap<=margin and arc<=base_arc+margin):
                return base
        elif reason not in SUPPORT_FAILURES:
            # Far conflicting hypotheses can be deferred only when they do
            # not support a competing near corridor.
            other_ids = set(by)-{meta['observed_id']}
            for identity in other_ids:
                try:
                    ground = self.boundary(by[identity]['points'],camera)
                except ValueError:
                    continue
                if np.linalg.norm(ground,axis=1).min() <= np.linalg.norm(points[0])+tolerance:
                    raise ValueError(reason)
        align = result.get('_align_previous')
        if align and old.previous_path is not None:
            reference = align(old.previous_path,old.previous_path_stamp)
            if reference is not None and len(near(reference))>=2 and agreement(near(points),near(reference),tolerance) is False:
                if base is not None:
                    return base
                raise ValueError('CENTER_TEMPORAL_DISAGREEMENT')
        meta.update(width_updated=bool(base and base[1].get('width_updated')),selection='confirmed_near_observation')
        if base is None:
            self.single_travel_bound=meta['single_distance_bound_m']
        return points,meta
