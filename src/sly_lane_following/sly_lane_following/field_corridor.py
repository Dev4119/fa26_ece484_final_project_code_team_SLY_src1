"""Surveyed-width lane geometry and a live, signed perimeter witness."""
import copy

import numpy as np

from .geometry import smooth_boundary
from .handoff import near_evidence, relative_to_path
from .observed_corridor import ObservedCorridor, SUPPORT_FAILURES, agreement
from .turn_recovery import IslandTurn
from .island_handoff import IslandHandoff


def signed_separation(edge, reference):
    """Median normal offset on their jointly observed, similarly directed arc."""
    supported, distances = relative_to_path(edge, reference)
    common = edge[supported]
    if len(common) < 4 or np.linalg.norm(common[-1] - common[0]) < .45:
        return None
    start, end = [np.argmin(np.linalg.norm(reference - p, axis=1)) for p in common[[0, -1]]]
    if end <= start:
        return None
    first = common[-1] - common[0]
    second = reference[end] - reference[start]
    if first @ second < np.cos(np.deg2rad(22)) * np.linalg.norm(first) * np.linalg.norm(second):
        return None
    values = distances[supported]
    median = np.median(values)
    if np.percentile(np.abs(values - median), 90) > .25:
        return None
    return float(median)


def shared_prefix(path, curves, limit, cap, tolerance):
    """Trim the observed path at the first disagreement; never extrapolate an input."""
    curves = [p[np.linalg.norm(p, axis=1) <= cap] for p in curves]
    if any(len(p) < 2 or np.any(np.diff(p[:, 0]) <= 0) for p in curves):
        return None
    lo = max(p[0, 0] for p in curves)
    hi = min(limit, *(p[-1, 0] for p in curves))
    if hi-lo < .30 or lo-min(p[0, 0] for p in curves[1:]) > .5:
        return None
    x = np.linspace(lo, hi, int(np.ceil((hi-lo)/.06))+1)
    ys = np.asarray([np.interp(x, p[:, 0], p[:, 1]) for p in curves])
    bad = np.flatnonzero(np.ptp(ys, axis=0) > tolerance)
    end = int(bad[0]) if len(bad) else len(x)
    if end < 2 or x[end-1]-lo < .30:
        return None
    slopes = (ys[:, end-1]-ys[:, 0]) / (x[end-1]-lo)
    if np.ptp(np.arctan(slopes)) > np.radians(18):
        return None
    return np.column_stack((x[:end], np.interp(x[:end], path[:, 0], path[:, 1])))


class FieldCorridor(ObservedCorridor):
    def __init__(self, config, projector):
        self.site_width = float(config['field_width_m'])
        self.site_radius = float(config['field_width_radius_m'])
        self.outer_side = config.get('field_outer_side', 'off')
        if not 1 < self.site_width < 6 or not 0 < self.site_radius < self.site_width / 2:
            raise ValueError('INVALID_FIELD_WIDTH')
        if self.outer_side not in ('left', 'right', 'off'):
            raise ValueError('INVALID_OUTER_SIDE')
        super().__init__(config, projector)

    def reset(self):
        super().reset()
        self.outer_id = self.outer_stamp = self.outer_points = None
        self.pending_outer = None
        self.outer_count = 0
        self.returning_pair = None
        self.anchor_role = None
        self.last_signed = set()
        self.downstream_pair = None
        self.field_diagnostic = {}
        self.island = IslandTurn() if self.cfg.get("field_island_turn") else None
        self.island_handoff = IslandHandoff() if self.island else None

    def lane_width(self, observations):
        return self.site_width

    def width_uncertainty(self, age):
        # The painted width of a surveyed course does not drift with elapsed time.
        # Current projection residual and temporal identity are still checked.
        return self.site_radius

    def propose_width(self, width, mad, boundaries, candidates, ids, stamp):
        pending, estimate = super().propose_width(width, mad, boundaries, candidates, ids, stamp)
        measured = self.width_quality.get('local_width_m')
        if self.width_fresh and abs(measured - self.site_width) > self.cfg['width_change_max_m']:
            raise ValueError('WIDTH_CHANGED')
        return pending, estimate

    def continuity(self, candidate, stamp):
        try:
            return super().continuity(candidate, stamp)
        except ValueError as error:
            if str(error) not in ('BOUNDARY_ASSOCIATION_UNVERIFIED', 'BOUNDARY_TEMPORAL_JUMP'):
                raise
            # On oblique paint, a small shift across the stripe can produce a
            # large horizontal shift at a fixed row. Measure the same section
            # of paint, even when the near end is clipped in only one frame.
            seen, previous = self.observed[candidate['id']]
            now = np.asarray(candidate['points'])
            dt = (stamp - seen) / 1e9
            row_jump = str(error) == 'BOUNDARY_TEMPORAL_JUMP'
            if row_jump and dt > .15:
                raise
            traces = []
            for raw in (previous, now):
                dx, dy = np.ptp(raw, axis=0)
                # On a clipped stripe, use its better-conditioned coordinate.
                # The same signed normal separation, overlap and tangent tests
                # still apply at both ends of the shared paint.
                if dx < dy or dx < 24:
                    raise
                if np.sum(np.abs(np.diff(raw[:, 0]))) > 1.15*dx:
                    raise
                order = np.argsort(raw[:, 0])
                traces.append(raw[order])
            a, b = traces
            lo, hi = max(a[0, 0], b[0, 0]), min(a[-1, 0], b[-1, 0])
            span = hi-lo
            if span < 24 or row_jump and span < .70*min(np.ptp(a[:,0]),np.ptp(b[:,0])):
                raise
            x = np.linspace(lo, hi, 16)
            first, second = [np.interp(x, line[:, 0], line[:, 1]) for line in traces]
            slope_change = abs((first[-1]-first[0])-(second[-1]-second[0])) / (hi-lo)
            separation = abs(first-second)
            if (slope_change > .2 or np.percentile(separation, 90) > 12 + 120*dt
                    or row_jump and max(separation[0],separation[-1]) > 12 + 120*dt):
                raise ValueError('BOUNDARY_TEMPORAL_JUMP') from error

    def perimeter(self, result, stamp, camera):
        state = dict(state='unconfirmed', id=None, adjacency='unknown', divider=None)
        self.field_diagnostic = state
        if self.outer_side == 'off':
            state['state'] = 'disabled'
            return {}
        curves = {}
        for b in result.get('candidates', ()):
            if b['score'] < .7:
                continue
            try:
                points = self.boundary(b['points'], camera)
                curves[b['id']] = smooth_boundary(points)[0]
            except ValueError:
                continue

        sign = 1 if self.outer_side == 'left' else -1
        tolerance = self.cfg['width_change_max_m']
        inward = {key: [] for key in curves}
        for key, curve in curves.items():
            for other, neighbor in curves.items():
                if key == other:
                    continue
                d = signed_separation(neighbor, curve)
                if d is not None and abs(d + sign * self.site_width) <= tolerance:
                    inward[key].append(other)

        # Anchor to the established pair; accept one further, visibly separated
        # perimeter stripe when a whole neighboring lane lies between them.
        edge = self.ids.get(self.outer_side)
        outside = [key for key, neighbors in inward.items() if edge in neighbors]
        stable = self.outer_stamp is not None and 0 < stamp-self.outer_stamp <= 250_000_000
        identity = None
        if stable:
            motion = result.get('_align_confirmed')
            aligned = motion(self.outer_points, self.outer_stamp) if motion else None
            ref = aligned if aligned is not None else self.outer_points
            matches = [key for key, line in curves.items()
                       if agreement(line, ref, self.cfg['center_agreement_m']) is True]
            if len(matches) == 1:
                identity = matches[0]
        # On re-entry require independent paired evidence across distinct frames.
        if identity is None:
            candidate = None
            opposite = self.ids.get('right' if sign == 1 else 'left')
            if len(outside) == 1 and inward[outside[0]] == [edge]:
                candidate = outside[0]
            elif not outside and edge in curves and inward[edge] == [opposite]:
                candidate = edge
            consecutive = self.pending_outer and self.pending_outer[0] == candidate and 0 < stamp-self.pending_outer[1] <= 150_000_000
            self.outer_count = self.outer_count + 1 if consecutive else 1
            self.pending_outer = (candidate, stamp)
            if candidate is not None and self.outer_count >= 3:
                identity = candidate
        else:
            self.pending_outer = None
            self.outer_count = 0
        if identity is None:
            return curves
        self.outer_id, self.outer_points, self.outer_stamp = identity, curves[identity], stamp
        neighbors = inward[identity]
        state.update(state='tracked', id=identity)
        opposite = self.ids.get('right' if sign == 1 else 'left')
        if identity == edge and opposite in neighbors:
            # A third fragment further along the road does not change a
            # measured pair already enclosing the vehicle.
            state['adjacency'] = 'adjacent'
        elif len(neighbors) > 1:
            state['adjacency'] = 'ambiguous'
        elif len(neighbors) == 1:
            first = neighbors[0]
            # An intermediate stripe and a second consecutive lane establish
            # the exit layout. If only the intermediate stripe survives, keep
            # its verified ego-side role. A single far line cannot seed a lane.
            if edge == identity:
                # An already confirmed ego edge remains adjacent even if there
                # is another parallel lane beyond the opposite ego boundary.
                state['adjacency'] = 'adjacent'
            elif edge == first:
                state.update(adjacency='across_neighbor', divider=first)
        elif edge == identity:
            state['adjacency'] = 'adjacent'
        return curves

    def start_reacquisition(self):
        witness, handoff = self.island, self.island_handoff
        super().start_reacquisition()
        # A fresh ego-pair search forgets lane IDs. An observed island end
        # can still be associated by geometry until its own timestamps expire.
        self.island, self.island_handoff = witness, handoff

    def compute(self, result, stamp, camera):
        curves = self.perimeter(result, stamp, camera)
        frame = dict(result, _field_curves=curves)
        try:
            path, meta = super().compute(frame, stamp, camera)
        except ValueError as exc:
            recoverable = SUPPORT_FAILURES | {'REACQUISITION_IDENTITY_CONFLICT',
                                              'REACQUISITION_WIDTH_CONFLICT'}
            mask = frame.get('_field_mask')
            if (self.island is None or mask is None or str(exc) not in recoverable
                    or self.field_diagnostic.get('adjacency') == 'ambiguous'):
                raise
            clipped = self.island.follow_border(frame, stamp, camera, self, mask)
            alternative = self.island.recover(frame, stamp, camera, self, mask)
            if alternative is None:
                alternative = clipped
            new_arm = self.island_handoff.update(frame, stamp, self, camera)
            ref=self.island_handoff.reference
            alternative=ref.select(alternative,new_arm,stamp,frame.get('_field_motion'),self.cfg['lookahead_m'])
            if alternative is None:
                alternative = self.island_handoff.registered_inner(frame, stamp, self, camera)
            if alternative is None:
                alternative=ref.consume(frame,stamp,self,camera)
            if alternative is None:
                raise
            path, meta = alternative
            self.validate_selected_path(frame, path, meta, camera)
            if meta.get('observed_role'):
                ref.remember_station(stamp,path,meta['observed_role'],self.cfg['lookahead_m'])
            if meta.get('turn_evidence') not in ('motion_matched_island', 'registered_inner_paint','registered_reference','registered_station'):
                self.island_handoff.observe_inner(stamp, path, meta, self, camera)
            return path, meta
        if self.island is not None:
            self.island.observe_lane(path, stamp)
            self.island.remember_border(frame, meta, stamp)
            approach = self.island.approach
            sign = approach[-1][1] if len(approach) >= 3 and len({item[1] for item in approach}) == 1 else 0
            self.island_handoff.observe(stamp, path, sign, frame, camera, self, meta)
            self.island_handoff.update(frame, stamp, self, camera)
        return path, meta

    def downstream_role(self, result, current, anchor, old, by, stamp):
        """Bind an opposite role to a measured exit when the two paint arcs do not overlap."""
        curves = result['_field_curves']
        opposite = 'right' if anchor == 'left' else 'left'
        width = self.site_width
        tolerance = self.cfg['center_agreement_m']
        reference = np.asarray(current)
        if len(reference) < 4:
            return None
        tail = reference[-1]
        tangent = tail - reference[-4]
        length = np.linalg.norm(tangent)
        if length < .1:
            return None
        tangent = tangent / length
        normal = np.array([-tangent[1], tangent[0]])
        sign = 1. if opposite == 'right' else -1.
        matches = []
        for key, curve in curves.items():
            if key in old.ids.values() or self.current_tracks.get(key, {}).get('count', 0) < 3:
                continue
            if result.get('_retired_roles', {}).get(key, opposite) != opposite:
                continue
            # A painted pair farther along the curve independently pins this
            # edge's side. Its middle must meet the observed incoming center.
            partners = []
            for partner, line in curves.items():
                if (key == partner or partner == old.ids.get(anchor)
                        or result.get('_retired_roles', {}).get(partner, anchor) != anchor):
                    continue
                d = signed_separation(curve, line)
                if d is not None and abs(d + sign * width) <= self.cfg['width_change_max_m']:
                    partners.append(partner)
            if len(partners) != 1:
                continue
            try:
                p, t = smooth_boundary(curve)
            except ValueError:
                continue
            center = p + sign * width/2 * np.column_stack((-t[:, 1], t[:, 0]))
            head = center[0]
            if np.linalg.norm(head) > self.cfg['single_observed_target_max_m']:
                continue
            delta = head - tail
            near_tangent = center[3] - center[0]
            norm = np.linalg.norm(near_tangent)
            if (norm < .1 or near_tangent @ tangent < norm * np.cos(np.deg2rad(25))
                    or not 0 <= delta @ tangent <= width/2
                    or abs(delta @ normal) > tolerance):
                continue
            matches.append((key, partners[0]))
        if len(matches) != 1:
            return None
        pair = matches[0]
        prev = old.downstream_pair
        count = prev[2]+1 if prev and prev[0] == pair and 0 < stamp-prev[1] <= 150_000_000 else 1
        self.downstream_pair = (pair, stamp, count)
        return (opposite, pair[0]) if count >= 3 else None

    def resolve_conflicting_offers(self, result, stamp, camera, old, by, offers):
        if self.outer_side == 'off' or not offers or old.previous_path is None:
            return None
        age = stamp - old.previous_path_stamp
        if age <= 0:
            return None
        recent = age <= 150_000_000
        reference = None
        if recent:
            align = result.get('_align_confirmed')
            reference = align(old.previous_path, old.previous_path_stamp) if align else None
            if reference is None:
                reference = old.previous_path
        else:
            # The metric path expired. Both signed paint tracks must still be
            # observed on consecutive images and independently support a target.
            roles = {(role, meta['observed_id']) for role, _, meta, _ in offers}
            if len(roles) != 2 or roles != set(old.ids.items()) or not roles <= old.last_signed:
                return None
            if any(key not in old.observed or not 0 < stamp-old.observed[key][0] <= 150_000_000
                   for _, key in roles):
                return None
        candidates = []
        cap = self.cfg['single_observed_target_max_m']
        tolerance = self.cfg['center_agreement_m']
        for role, path, meta, _ in offers:
            identity = meta['observed_id']
            if old.ids.get(role) != identity:
                continue
            evidence = near_evidence(by.values(),path,self.site_width,self.projector,camera,cap)
            signed = {(m['side'],m['id']) for m in evidence['matches']} & old.last_signed
            if (evidence['conflict'] or (role,identity) not in signed
                    or {side for side,_ in signed} != {'left','right'}):
                continue
            candidates.append((role,path,meta))
        if not candidates or (not recent and len(candidates) != 2):
            return None
        # The steering target may use only the initial arc on which history
        # and every currently credible single-side option agree. Disjoint
        # painted arcs cannot authorize the space between them.
        candidates.sort(key=lambda item: (
            (item[0], item[2]['observed_id']) != old.anchor_role, np.linalg.norm(item[1][0])))
        for role, path, meta in candidates:
            current = [p for _,p,_,_ in offers]
            prefix = shared_prefix(path, [reference if recent else path] + current,
                                   cap, cap, tolerance)
            if prefix is not None:
                break
            if not recent:
                continue
            prefix = self.split_edge_prefix(role, path, meta, offers, old, by, camera, reference)
            if prefix is not None:
                break
        else:
            return None
        self.ids = old.ids.copy()
        self.widths, self.last_dual, self.width_radius = old.widths, old.last_dual, old.width_radius
        self.single_travel_bound = meta['single_distance_bound_m']
        selection = 'continued_shared_near_arc' if recent else 'two_current_signed_edges'
        meta.update(width_updated=False, selection=selection,
                    reliable_forward_end_m=float(prefix[-1,0]))
        return prefix,meta

    def split_edge_prefix(self, role, path, meta, offers, old, by, camera, reference):
        """Two fragments of one signed edge can have disjoint near and far support."""
        opposite = 'right' if role == 'left' else 'left'
        far = [p[0, 0] for side, p, _, _ in offers if side == opposite]
        if not far or min(far) <= path[0, 0] + .5:
            return None
        limit = min(far)
        cap = self.cfg['single_observed_target_max_m']
        valid = []
        for side, key in old.last_signed:
            if side != opposite or key == old.ids.get(opposite) or key not in by:
                continue
            edge = by[key]
            if edge['score'] < .7 or len(edge.get('knots', ())) < 4:
                continue
            try:
                # Calculate the replacement arc from measured paint samples.
                ground = self.boundary(edge['knots'], camera)
                points, tangents = smooth_boundary(self.single_boundary_window(ground, self.site_width))
            except ValueError:
                continue
            sign = -1. if opposite == 'left' else 1.
            center = points + sign * self.site_width/2 * np.column_stack((-tangents[:,1], tangents[:,0]))
            prefix = shared_prefix(path, [reference, path, center], limit, cap,
                                   self.cfg['center_agreement_m'])
            if prefix is None:
                continue
            evidence = near_evidence(by.values(), prefix, self.site_width, self.projector, camera, cap)
            signed = {(m['side'],m['id']) for m in evidence['matches']}
            if not evidence['conflict'] and {(role, meta['observed_id']), (opposite,key)} <= signed:
                valid.append(prefix)
        return valid[0] if len(valid) == 1 else None

    def choose(self, result, stamp, camera, old, by, base, reason):
        points, meta = super().choose(result, stamp, camera, old, by, base, reason)
        self.downstream_pair = None
        # Successful single-side tracking must still listen for a returning
        # opposite edge. The original recovery path runs only after a rejection.
        if (self.outer_side != 'off' and meta.get('observed_id') is not None
                and len(old.ids) == 2 and sum(i in by for i in old.ids.values()) == 1
                and len(by) >= 2):
            witness = copy.copy(old)
            witness.pair_witness = old.returning_pair
            trial = copy.copy(self)
            trial.last_candidates = {}
            recovered = trial.observed_return(result, stamp, camera, witness, by)
            self.returning_pair = trial.pair_witness
            if recovered and recovered[1].get('selection') == 'observed_opposite_return':
                self.ids = trial.ids.copy()
                meta['field_returning_pair'] = self.ids.copy()
            else:
                anchor = next((side for side, key in old.ids.items() if key == meta['observed_id']), None)
                role = self.downstream_role(result, points, anchor, old, by, stamp) if anchor else None
                if role:
                    side, identity = role
                    self.ids = dict(old.ids, **{side: identity})
                    meta['field_exit_pair'] = self.ids.copy()
        else:
            self.returning_pair = None
        return points, meta

    def validate_selected_path(self, result, points, meta, camera):
        diag = self.field_diagnostic
        if diag.get('adjacency') == 'ambiguous':
            raise ValueError('FIELD_EXIT_AMBIGUOUS')
        if diag.get('adjacency') == 'across_neighbor':
            divider = result['_field_curves'][diag['divider']]
            signed = signed_separation(points, divider)
            direction = -1 if self.outer_side == 'left' else 1
            if signed is not None and abs(signed-direction*self.site_width/2) > self.cfg['width_change_max_m']:
                raise ValueError('FIELD_EXIT_WRONG_CORRIDOR')
        if meta.get('observation_mode') == 'field_turn_reference':
            meta['field_perimeter'] = diag.copy()
            return  # A registered prefix supplies a target, not a new boundary identity.
        self.anchor_role = None
        self.last_signed = set()
        if self.outer_side != 'off':
            evidence = near_evidence(result['candidates'],points,self.site_width,self.projector,
                                     camera,self.cfg['single_observed_target_max_m'])
            if not evidence['conflict']:
                self.last_signed = {(m['side'],m['id']) for m in evidence['matches']}
                identity = meta.get('observed_id')
                self.anchor_role = next(((side,key) for side,key in self.ids.items()
                                         if key == identity and (side,key) in self.last_signed),None)
        meta['field_perimeter'] = diag.copy()
