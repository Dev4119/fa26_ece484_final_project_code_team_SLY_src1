import copy
import numpy as np
import pytest

from sly_lane_following.geometry import GroundProjector, VisualPurePursuit
from test_single_boundary import CAM, single, straight
from test_width_history import QUALITY


CONFIG = dict(QUALITY, field_width_m=3.2, field_width_radius_m=.10, field_outer_side='left',
              center_agreement_m=.25, width_change_max_m=.3, observed_lane_handoff=True,
              single_observed_target_max_m=7., single_fit_arc_m=1.5, width_min_arc_m=1.5)


def extra_line(y, identity):
    x = np.linspace(4., 11., 60)
    pts = GroundProjector(CONFIG).image(np.column_stack((x, x*0+y)), CAM)
    return dict(id=identity, score=1., points=pts[np.argsort(pts[:,1])].tolist())


def warm():
    servo=VisualPurePursuit(CONFIG)
    for i in range(10):
        result=servo.compute(straight(), (600,800), 1000000000+i*100000000, CAM)
    assert result['valid'], result
    return servo


def test_width_does_not_expire_with_current_observations():
    servo=warm()
    last_dual=servo.corridor.last_dual
    right=single(straight(),'right')
    for i in range(250):
        out=servo.compute(right,(600,800),2000000000+i*100000000,CAM)
        assert out['valid'], out
        assert out['width_radius_m'] == .1
        assert abs(out['metric_path'][0][1]) < .01
    assert servo.corridor.last_dual == last_dual
    right['candidates'][0]['residual_px']=30.
    assert not servo.compute(right,(600,800),27000000000,CAM)['valid']


def test_parallel_lane_beyond_opposite_edge_preserves_ego_corridor():
    servo = warm()
    frame = straight()
    frame['candidates'].append(extra_line(-4.8, 32))
    for i in range(8):
        out = servo.compute(frame, (600,800), 2000000000+i*100000000, CAM)
        assert out['valid']
    assert servo.corridor.field_diagnostic['adjacency'] == 'adjacent'


def test_width_cannot_bootstrap_an_unknown_single_edge():
    servo=VisualPurePursuit(CONFIG)
    assert not servo.compute(single(straight(),'left'),(600,800),1000000000,CAM)['valid']


@pytest.mark.parametrize('side,perimeter_y,divider', [('left',4.8,1),('right',-4.8,2)])
def test_outer_across_neighbor_is_separate_from_ego_role(side,perimeter_y,divider):
    servo=VisualPurePursuit(dict(CONFIG,field_outer_side=side))
    inputs=straight()
    inputs['candidates'].append(extra_line(perimeter_y,33))
    for i in range(15):
        out=servo.compute(inputs,(600,800),1000000000+i*100000000,CAM)
    assert out['valid'], out
    state=servo.corridor.field_diagnostic
    assert (state['id'],state['divider'],state['adjacency']) == (33,divider,'across_neighbor')
    assert abs(out['metric_path'][0][1]) < .01
    changed=copy.deepcopy(inputs)
    changed['candidates'][-1]['id']=45
    servo.compute(changed,(600,800),2500000000,CAM)
    assert servo.corridor.field_diagnostic['id'] == 45



def test_shallow_stripe_continuity_uses_real_shared_image_columns():
    geometry = warm().corridor
    x = np.linspace(50, 220, 30)
    old = np.column_stack((x, 180+x*.05))
    geometry.observed[41] = (1000000000, old)
    geometry.continuity(dict(id=41,points=old + [5., 1.]), 1033333333)
    with pytest.raises(ValueError, match='BOUNDARY_TEMPORAL_JUMP'):
        geometry.continuity(dict(id=41,points=old + [5., 35.]), 1033333333)
    with pytest.raises(ValueError, match='BOUNDARY_ASSOCIATION_UNVERIFIED'):
        geometry.continuity(dict(id=41,points=old + [300., 1.]), 1033333333)


def test_disjoint_exit_pair_requires_unique_width_and_continuous_entry():
    g = warm().corridor
    near = np.column_stack((np.linspace(3., 4.5, 14), np.zeros(14)))
    def edge(x0, x1, y):
        return np.column_stack((np.linspace(x0, x1, 32), np.full(32, y)))
    curves = {11: edge(5.2, 11., -1.6), 12: edge(7.5, 11., 1.6)}
    by = {i: {} for i in curves}
    g.current_tracks = {i: {'count': 5} for i in curves}
    frame = {'_field_curves': curves}
    for idx in range(3):
        stamp = 2_000_000_000 + idx * 50_000_000
        role = g.downstream_role(frame, near, 'left', copy.copy(g), by, stamp)
        assert role == (('right', 11) if idx == 2 else None)
    # The same well-measured pair in a neighboring lane has no entry support.
    displaced = {'_field_curves': {i: line + [0., 3.2] for i, line in curves.items()}}
    assert g.downstream_role(displaced, near, 'left', copy.copy(g), by, stamp+50_000_000) is None
    assert g.downstream_role({'_field_curves': {11: curves[11]}}, near, 'left',
                             copy.copy(g), by, stamp+50_000_000) is None



def test_verified_exit_is_remembered_by_image_tracker():
    from sly_lane_following.core import LaneDetector
    tracker = LaneDetector.__new__(LaneDetector)
    tracker.roles = {1: 'left', 2: 'right'}
    tracker.retired_roles = {}
    tracker.role_seen_stamp = 100
    tracker.remember_field_exit({'left': 1, 'right': 9}, [{'id': 1}], 150)
    assert 9 not in tracker.roles and tracker.role_seen_stamp == 100
    tracker.remember_field_exit({'left': 1, 'right': 9}, [{'id': 1}, {'id': 9}], 200)
    assert tracker.roles[9] == 'right' and tracker.role_seen_stamp == 200
    assert tracker.previous_pair == (1, 9)
    tracker.remember_field_exit({'left': 9, 'right': 1}, [{'id': 1}, {'id': 9}], 300)
    assert tracker.roles[9] == 'right' and tracker.role_seen_stamp == 200


def test_oblique_fragment_uses_shared_paint_when_either_end_is_clipped():
    geometry = warm().corridor
    x = np.arange(0., 202., 2.)
    full = np.column_stack((x, 410. + .30*x))
    geometry.observed[41] = (1_000_000_000, full)
    short = full[25:].copy()
    short[:, 1] += 7. * np.clip((180.-short[:,0])/50., 0., 1.)
    geometry.continuity(dict(id=41, points=short), 1_033_333_333)
    geometry.continuity(dict(id=41, points=short[:-10]), 1_033_333_333)
    with pytest.raises(ValueError, match='BOUNDARY_TEMPORAL_JUMP'):
        geometry.continuity(dict(id=41, points=short + [0., 24.]), 1_033_333_333)


def test_prior_side_needs_both_current_edges_and_shared_recent_geometry():
    old = warm().corridor
    old.last_choice = 'mixed_near_confirmed'
    old.anchor_role = 'left',1
    old.last_signed = {('left',1), ('right',2), ('right',8)}
    s = old.previous_path_stamp
    x = np.linspace(4., 6.4, 32)
    path = np.column_stack((x, 0*x))
    old.previous_path = path.copy()
    by = {1: extra_line(1.6,1), 2: extra_line(-1.6,2)}
    offers = [('left',path,{'observed_id':1,'single_distance_bound_m':.05},2.)]
    trial = copy.deepcopy(old)
    _, meta = trial.resolve_conflicting_offers({},s+50_000_000,CAM,old,by,offers)
    assert meta['selection'] == 'continued_shared_near_arc'
    # A signed paint fragment seen on both captures can corroborate the same
    # near path without changing the stored identity of the opposite boundary.
    replacement = {1:by[1],8:extra_line(-1.6,8)}
    trial.resolve_conflicting_offers({},s+50_000_000,CAM,old,replacement,offers)
    assert trial.ids == old.ids
    for time, candidates in [(s+50_000_000,{1:by[1]}),
                             (s+50_000_000,{1:by[1],9:extra_line(-1.6,9)}),
                             (s+50_000_000,{**by,3:extra_line(.2,3)}),
                             (s+500_000_000,by)]:
        assert trial.resolve_conflicting_offers({},time,CAM,old,candidates,offers) is None
    old.previous_path = path + [0., 3.2]
    assert trial.resolve_conflicting_offers({},s+50_000_000,CAM,old,by,offers) is None


def test_disagreeing_exits_can_only_authorize_their_shared_observed_prefix():
    old = warm().corridor
    x = np.linspace(4.,6.4,50)
    near = np.column_stack((x, 0*x))
    fork = np.column_stack((x, .9*np.maximum(0,x-4.8)))
    old.previous_path = near
    old.anchor_role = None
    old.last_signed = {('left',1),('right',2)}
    by={1:extra_line(1.6,1),2:extra_line(-1.6,2)}
    options=[('left',near,{'observed_id':1,'single_distance_bound_m':.1},2.),
             ('right',fork,{'observed_id':2,'single_distance_bound_m':.1},2.)]
    p,_ = old.resolve_conflicting_offers({},old.previous_path_stamp+50_000_000,CAM,old,by,options)
    assert 4.8 <= p[-1,0] < 5.1
    far = fork.copy()
    far[:,0] += 3.0
    assert old.resolve_conflicting_offers({},old.previous_path_stamp+50_000_000,CAM,old,by,
        [options[0],('right',far,options[1][2],2.)]) is None


def test_opposite_fragment_can_confirm_the_near_arc_before_a_disjoint_offer():
    old = warm().corridor
    x = np.linspace(4., 6., 40)
    center = np.column_stack((x, 0*x))
    far = center + [1.5, 0.]
    old.previous_path = center
    old.last_signed = {('left', 1), ('right', 2), ('right', 3)}
    left = extra_line(1.6, 1)
    right_far = extra_line(-1.6, 2)
    right_near = extra_line(-1.6, 3)
    pr = GroundProjector(CONFIG)
    q = pr.image(np.column_stack((x, 0*x-1.6)), CAM)
    right_near['points'] = right_near['knots'] = q[np.argsort(q[:,1])]
    by = {1:left, 2:right_far, 3:right_near}
    options = [('left', center, {'observed_id':1, 'single_distance_bound_m':.02}, 2.),
               ('right', far, {'observed_id':2, 'single_distance_bound_m':.02}, 2.)]
    near = old.split_edge_prefix('left', center, options[0][2], options, old, by, CAM, center)
    assert near is not None and 4.8 < near[-1,0] <= far[0,0]
    old.last_signed.remove(('right',3))
    assert old.split_edge_prefix('left', center, options[0][2], options, old, by, CAM, center) is None


def test_fragment_expansion_uses_its_dominant_observed_axis():
    geometry = warm().corridor
    x = np.linspace(0., 160., 64)
    line = np.column_stack((x, 440 + .55*x))
    short = line[19:].copy()
    geometry.observed[12] = (1_000_000_000,short)
    # Same stripe expands uphill. A small local displacement looks larger at
    # fixed y than at fixed x on this oblique fragment.
    current = line.copy()
    current[:,1] += 12. * np.maximum(0, 1-np.abs(current[:,0]-86)/70.)
    geometry.continuity({'id':12,'points':current},1_033_333_333)
    with pytest.raises(ValueError,match='BOUNDARY_TEMPORAL_JUMP'):
        geometry.continuity({'id':12,'points':line+[0,25.]},1_033_333_333)

def test_two_current_edges_reconfirm_after_metric_history_expires():
    corridor = warm().corridor
    stamp = corridor.previous_path_stamp + 200_000_000
    x = np.linspace(4., 6., 32)
    path = np.column_stack((x, 0*x))
    by = {1: extra_line(1.6, 1), 2: extra_line(-1.6, 2)}
    offers = [(role, path.copy(), {'observed_id': key, 'single_distance_bound_m': .02}, 2.)
              for role, key in corridor.ids.items()]
    corridor.last_signed = set(corridor.ids.items())
    for key, edge in by.items():
        corridor.observed[key] = (stamp-33_000_000, np.asarray(edge['points']))
    trial = copy.deepcopy(corridor)
    current, meta = trial.resolve_conflicting_offers({}, stamp, CAM, corridor, by, offers)
    assert meta['selection'] == 'two_current_signed_edges'
    assert np.allclose(current[:, 1], 0.) and trial.ids == corridor.ids
    assert trial.resolve_conflicting_offers({}, stamp, CAM, corridor, by, offers[:1]) is None
    competing = by.copy()
    competing[3] = extra_line(.1, 3)
    assert trial.resolve_conflicting_offers({}, stamp, CAM, corridor, competing, offers) is None
    corridor.observed[2] = (stamp-300_000_000, np.asarray(by[2]['points']))
    assert trial.resolve_conflicting_offers({}, stamp, CAM, corridor, by, offers) is None
