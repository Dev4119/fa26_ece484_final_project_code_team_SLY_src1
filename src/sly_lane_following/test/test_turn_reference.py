"""Field-fork reference regression tests."""
from types import SimpleNamespace

import numpy as np
import pytest

from sly_lane_following.turn_handback import TurnHandback
from sly_lane_following.turn_reference import fork_translation, make_reference, TurnReference


class PixelProjector:
    def image(self, line, camera):
        return np.asarray(line) * 12 + 70


def test_reference_requires_current_support_from_both_arms():
    import cv2
    right = np.column_stack((np.linspace(-2, 2, 40), np.linspace(0.5, 3, 40)))
    left = right * [1, -1]
    mask = np.zeros((150, 150), np.uint8)
    projector = PixelProjector()
    for arms in ([], [left], [left, right]):
        for arm in arms:
            cv2.polylines(mask, [np.rint(projector.image(arm, {})).astype('int32')], False, 255, 2)
        shift = fork_translation([left, right], projector, {}, mask, .175)
        if len(arms) < 2:
            assert shift is None
        else:
            np.testing.assert_array_equal(shift, [0., 0.])


def test_conflicting_branch_directions_do_not_form_reference():
    x = np.linspace(1, 3, 8)
    incoming = np.column_stack((x, x * .5))
    assert make_reference(incoming, incoming + .1, incoming + .2, 3.53, .45, 2.565) is None


def test_reference_requires_registered_history_and_cannot_refresh_itself():
    t = TurnHandback(3.53)
    lane = SimpleNamespace(reference_stamp_ns=10, epoch='p:1', stamp_ns=30)
    t.remember(lane, None)
    with pytest.raises(ValueError, match='SOURCE_UNKNOWN'):
        t.registered_reference(lane, None, None)
    ref = TurnReference()
    ref.snapshot = (100, 'p:1', None, [], 1, False, None)
    def forbidden(*args):
        raise AssertionError('motion must not be consulted outside the finite time span')
    for stamp in (90, 100, 3_000_000_101):
        assert ref.consume({'_field_motion': forbidden}, stamp, None, None) is None

def test_station_tracks_actual_lookahead_on_a_long_arc():
    path = np.array([[4., 0.], [4.5, 0.], [5., 0.], [5.5, 0.]])
    reference = TurnReference()
    reference.remember_station(10, path, 'left', 5.)
    _, station, _ = reference.cursor
    np.testing.assert_allclose(station[0], [5., 0.])
    assert station[1, 0] > station[0, 0]
