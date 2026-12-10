"""A regenerated visual ID can resume only with independent near-lane evidence."""
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from sly_lane_following.e4_continuation import MeasuredPath
from sly_lane_following.gem07_mission import Gem07Mission, ObservedLane
from sly_lane_following.lane_reidentification import measured_segment, same_near_path


def observed(stamp, epoch='run:4', offset=0.):
    path = ((4., offset), (5., offset), (6., offset), (7., offset))
    return ObservedLane(stamp, .4, .02, 'OK', 'MODEL_GROUND_PROJECTION', 'dual',
                        path, epoch, path)


def waiting():
    mission = Gem07Mission(profile='marked_lap', lidar_mode='stop-range',
                           recover_lane=True, max_speed=.4)
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] /
                          'config/e4_pure_pursuit.yaml').read_text())
    motion = MeasuredPath(cfg)
    for i in range(141):
        t = round(1.+.05*i, 3)
        motion.gear.append((t, 3))
        motion.wheel.append((t, 0.))
        motion.speed(t, .1 if t < 4. else 0.)
        mission.odom(t, 0., 0., 0., 0.)
        if t <= 3.:
            mission.observe_lane(observed(t, 'run:3'), t)
        if t == 2.2:
            assert mission.arm(t)[0]
        mission.tick(t)
    assert mission.armed and mission.wait_lane_recovery
    return mission, motion


def feed(mission, motion, lane, *, operator_free=True, speed=0.):
    now = lane.stamp
    mission.odom(now, 0., 0., 0., speed)
    motion.gear.append((now, 3))
    motion.wheel.append((now, 0.))
    motion.speed(now, speed)
    mission.observe_lane(lane, now, motion=motion, operator_free=operator_free)
    mission.confirm_identity(now, operator_free)
    return mission.tick(now)


def test_three_distinct_measured_frames_restore_existing_lease():
    mission, motion = waiting()
    for t in (8.05, 8.1, 8.15):
        assert feed(mission, motion, observed(t)) == (0., 0.)
    assert feed(mission, motion, observed(8.23))[0] > 0
    assert mission.recovery_epoch == 'run:4' and mission.armed


@pytest.mark.parametrize('failure', ['near_offset', 'adjacent_lane', 'direction', 'no_paint',
                                     'operator_held', 'moving', 'feedback_gap', 'other_tracker'])
def test_conflicts_or_missing_evidence_remain_stopped(failure):
    mission, motion = waiting()
    if failure == 'feedback_gap':
        motion.samples.clear()
    for t in (8.05, 8.1, 8.15, 8.23, 8.29):
        lane = observed(t, 'other:4' if failure == 'other_tracker' else 'run:4',
                        {'near_offset': .55, 'adjacent_lane': 2.8}.get(failure, 0.))
        if failure == 'no_paint':
            lane = replace(lane, measured_near_path=())
        if failure == 'direction':
            path = tuple((x, .23*(x-4.)) for x, _ in lane.path)
            lane = replace(lane, path=path, measured_near_path=path)
        assert feed(mission, motion, lane, operator_free=failure != 'operator_held',
                    speed=.1 if failure == 'moving' else 0.) == (0., 0.)
    assert mission.armed and mission.recovery_epoch == 'run:3'


def test_confirmation_does_not_survive_brake_or_expired_lease():
    mission, motion = waiting()
    for t in (8.05, 8.1, 8.15):
        feed(mission, motion, observed(t))
    mission.confirm_identity(8.16, operator_free=False)
    assert feed(mission, motion, observed(8.23)) == (0., 0.)
    mission.stop('OPERATOR_LOST')
    assert feed(mission, motion, observed(8.3)) == (0., 0.)
    assert not mission.armed
    mission, motion = waiting()
    for i in range(1, 304):
        now = 8.+.05*i
        mission.odom(now, 0., 0., 0., 0.)
        assert mission.tick(now) == (0., 0.)
    assert mission.auto_reauth and mission.state == 'WAIT_REAUTHORIZE'


def test_measured_spans_cannot_bridge_missing_paint_or_use_cached_geometry():
    frame = dict(valid=True, source='current', mode='dual', path=list(observed(1.).path),
                 observed_paint_x_m={'left': [[4., 5.], [6.6, 7.]], 'right': [[4.3, 5.1]]})
    part = measured_segment(frame)
    assert part[0][0] == 4.3 and part[-1][0] == 5.
    assert not measured_segment(dict(frame, source='cache'))
    assert not measured_segment(dict(frame, observed_paint_x_m={'left': [[4., 7.]]}))
    assert measured_segment(dict(frame, mode='single_left'))
    assert not same_near_path(part, ((4.85, 0.), (6., 0.)))
