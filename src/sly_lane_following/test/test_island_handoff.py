from types import SimpleNamespace

import numpy as np
import pytest

from sly_lane_following.island_handoff import IslandHandoff, align_paint, opposite_paint


def test_motion_stops_at_exposure_and_rejects_stale_feedback():
    history = SimpleNamespace(wheelbase=2.565, samples=[
        (1., 1., 0., None), (1.04, 1., 0., None), (1.2, 8., .5, None)])
    polyline = np.array([[4., 1.], [5., 1.]])
    np.testing.assert_allclose(align_paint(history, polyline, 1_000_000_000, 1_080_000_000, 3.5),
                               polyline-[.08, 0.])
    with pytest.raises(ValueError, match='MOTION_GAP'):
        align_paint(history, polyline, 1_000_000_000, 1_190_000_000, 3.5)


def test_opposite_stripe_must_be_on_correct_side_with_finite_overlap():
    edge = np.array([[2.,1.], [3.,1.], [4.,1.]])
    center = edge-[0.,1.5]
    outer = np.array([[2.5,-2.],[3.5,-2.]])
    assert opposite_paint(edge,center,-1,outer,3.,.3).tolist() == [False,True,False]
    assert not opposite_paint(edge,center,-1,outer+[0.,6.],3.,.3).any()
    assert not opposite_paint(edge,center,-1,outer[::-1],3.,.3).any()


def test_reobserving_inner_requires_fresh_actual_stripe():
    h = IslandHandoff()
    curve = np.array([[3.,-.5],[3.1,-.6],[3.2,-.7],[3.3,-.8]])
    h.inner = (1,curve,curve+[1.,1.],-1)
    mask = np.zeros((120,120),np.uint8)
    projector = SimpleNamespace(image=lambda p,c: p*10.+50.,
                                project=lambda p,c: ((p-50.)/10., np.ones(len(p),bool)))
    geo = SimpleNamespace(projector=projector,cfg={'single_observed_target_max_m':7.},
                          site_width=3.53,site_radius=.175)
    frame = {'_field_mask':mask,'_field_motion':lambda p,t:p,'candidates':[]}
    assert h.registered_inner(frame,100_000_001,geo,None) is None
    assert h.registered_inner(frame,200_000_001,geo,None) is None
    assert h.registered_inner({'_field_mask':mask},100_000_001,geo,None) is None
