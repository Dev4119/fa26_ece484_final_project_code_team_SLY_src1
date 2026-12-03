"""Image support and degeneracies of the observation-only GEM07 body estimate."""
import copy

import numpy as np

from sly_lane_following.footprint import BODY_HALF_M, footprint_observation


class TestProjection:
    def project(self, pixels, camera):
        return np.column_stack([pixels[:, 1], pixels[:, 0]-10]), np.ones(len(pixels), bool)


def observation(sides, **control):
    result = dict(candidates=[dict(id=i, knots=[[y+10, x] for x,y in points]) for i,points in sides],
                  selected=[1,2], control=dict(valid=True, observation_mode='dual', **control))
    before = copy.deepcopy(result)
    value = footprint_observation(result, TestProjection(), dict(width=100, height=100), {'left':1, 'right':2})
    assert result == before
    return value


def test_blind_front_visible_preview():
    value = observation([(1, [(6.,1.),(8.,1.)]), (2, [(6.,-1.),(8.,-1.)])])
    assert value['front_status'] == 'UNKNOWN'
    assert value['preview_status'] == 'INSIDE'
    assert np.isclose(value['preview_margin_m'], 1-BODY_HALF_M)
    assert value['wheel_status'] == 'UNKNOWN'


def test_crossing_one_side_is_evidence_positive_one_side_is_incomplete():
    value = observation([(1, [(3.,.5),(4.,.5)])])
    assert value['front_status'] == 'CROSSING'
    assert np.isclose(value['front_margin_m'], .5-BODY_HALF_M)
    assert observation([(1, [(3.,1.),(4.,1.)])])['front_status'] == 'UNKNOWN'


def test_gap_and_fold_are_unknown():
    value = observation([(1, [(2.,.5),(9.,.5)]), (2, [(3.,-1.),(4.,-1.)])])
    assert value['front_status'] == 'UNKNOWN'
    value = observation([(1, [(2.,.5),(4.,.5),(2.,1.)]), (2, [(3.,-1.),(4.,-1.)])])
    assert value['front_status'] == 'UNKNOWN'
