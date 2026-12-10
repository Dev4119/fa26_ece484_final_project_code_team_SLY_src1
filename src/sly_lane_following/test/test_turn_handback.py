"""Controller regression checks for reidentification on a moving field turn."""
from types import SimpleNamespace

import numpy as np
import pytest

from sly_lane_following.gem07_mission import Gem07Mission
from sly_lane_following.turn_handback import agrees_in_corridor, TurnHandback


def mission_at_turn():
    m = Gem07Mission(profile='marked_lap', lidar_mode='stop-range', recover_lane=True)
    m.turn = TurnHandback(3.53)
    m.armed = m.handoff = m.wait_lane_recovery = True
    m.recovery_started, m.recovery_epoch = 1., 'process:2'
    m.odom(2., 0., 0., 0., .8)
    m.lane = SimpleNamespace(stamp=2., error=lambda: '', epoch='process:3')
    return m


@pytest.mark.parametrize('block', ['operator', 'revoke', 'stop', 'odometry', 'input_gap', 'reauthorize', 'range', 'expired', 'partial_zero'])
def test_moving_recovery_cannot_override_higher_authority(block):
    m = mission_at_turn()
    assert m.rolling_handback(2., True)
    if block == 'revoke':
        m.armed = False
    elif block == 'stop':
        m.event_station = 3.
    elif block == 'odometry':
        m.odom_stamp = 1.
    elif block == 'input_gap':
        m.identity_input_gap = True
    elif block == 'reauthorize':
        m.auto_reauth = True
    elif block == 'range':
        m.range_wait = True
    elif block == 'expired':
        m.recovery_started = -20.
    elif block == 'partial_zero':
        m.zero_pending = 2.
    assert not m.rolling_handback(2., block != 'operator')


def test_arc_comparison_handles_transverse_geometry_but_rejects_opposing_arm():
    x = np.linspace(5., 5.08, 14)
    path = np.column_stack([x, np.linspace(-.8, -1.8, len(x))])
    assert agrees_in_corridor(path, path+[.10, .04], 3.53, consecutive=True)
    assert not agrees_in_corridor(path[::-1], path, 3.53)
    assert not agrees_in_corridor(path + [1., 0.], path, 3.53)


def test_new_process_cannot_inherit_turn_confirmation():
    m = mission_at_turn()
    m.lane.epoch = 'another:3'
    m.observe_new_identity(m.lane, 2., object(), True, object())
    assert m.identity_reason == 'TURN_CURRENT_IDENTITY_REQUIRED'
    assert not m.confirm_identity(2., True)
    assert m.recovery_epoch == 'process:2'
