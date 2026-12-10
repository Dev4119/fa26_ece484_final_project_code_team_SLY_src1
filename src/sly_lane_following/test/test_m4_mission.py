"""Highbay behavior tests use source timestamps and measured odometry."""
import math

from sly_lane_following.m4_mission import FRONT, HighbayMission, Lane


def empty(t):
    return Lane(t,0.,0.,'NO_SUPPORTED_EGO_PAIR','NO_RELIABLE_SINGLE_BOUNDARY','invalid',())


def observed(t, offset=0., steer=.04):
    return Lane(t,.2,steer,'VISION_VALID_PIXELS_ONLY','MODEL_GROUND_PROJECTION',
                'dual',((3.,offset),(4.,offset),(7.,offset),(10.,offset)))


def feed(m,t,x=0.,v=0.,path=empty,signs=(),space=9.):
    m.odom(t,x,0.,0.,v)
    m.scan(t,space)
    m.observe_lane(path(t))
    m.objects(t,[(x,y,t) for x,y in signs],m.travel)
    return m.tick(t)


def armed(mode):
    m = HighbayMission(mode)
    feed(m,0.)
    assert m.arm(0.)[0]
    return m


def test_wait_stays_stationary_and_debug_handover_is_one_way():
    waiting=armed('wait_lane')
    debug=armed('debug_straight')
    for n in range(1,8):
        t=.1*n
        assert feed(waiting,t)==(0.,0.)
        assert feed(debug,t)[0]>0.
    for n in range(8,12):
        feed(debug,n*.1,path=lambda t:observed(t,offset=2.))
        assert not debug.handoff
    previous=debug.out_steer
    for n in range(12,15):
        _,steer=feed(debug,n*.1,path=lambda t:observed(t,steer=.3))
        assert abs(steer-previous)<=.060001
        previous=steer
    assert debug.handoff and debug.state=='LANE_TRACK'
    assert feed(debug,1.5)==(0.,0.)
    assert not debug.armed and debug.reason=='NO_START_PATH'
    assert not debug.arm(1.5)[0]


def test_no_capture_stops_within_twenty_metres():
    m=armed('debug_straight')
    t=x=speed=0.
    while t<130 and m.armed:
        t+=.05
        x+=speed*.05
        speed,_=feed(m,t,x,speed)
    assert 19.97 <= x <= 20.
    assert not m.handoff and m.reason=='DEBUG_DISTANCE_LIMIT'


def test_obstacle_unknown_coverage_and_stale_inputs_latch_separately():
    for space,reason in ((.15,'OBSTACLE_IN_STOPPING_SPACE'),(None,'UNCONFIRMED_FORWARD_SPACE')):
        m=armed('debug_straight')
        assert feed(m,.1,space=space)==(0.,0.)
        assert m.reason==reason
        feed(m,.2,space=20.)
        assert not m.armed
    m=armed('debug_straight')
    m.odom(.1,0.,0.,0.,0.)
    assert m.tick(.12)[0]>0.
    m.scan(.54,9.); m.objects(.54,[],0.); m.observe_lane(empty(.54))
    m.tick(.54)
    m.tick(.62)
    assert m.reason=='STALE_ODOMETRY'


def test_one_stop_hold_and_resume_after_detection_dropout():
    m=armed('wait_lane')
    sign_x=6.
    x=speed=t=0.
    held=[]
    resumed=False
    while t<100 and x<sign_x+3.5:
        t+=.05
        x+=speed*.05
        # First allow rejected, adjacent-corridor marks. Actual sign then
        # disappears at close range but the stationary event must persist.
        signs=[(sign_x-x,-5.2)] if t<1. else ([(sign_x-x,-1.65)] if x<2. else [])
        speed,_=feed(m,t,x,speed,observed,signs)
        if m.state=='STOP_HOLD':
            held.append(t)
            assert .3 <= sign_x-x-FRONT <= .7
        if m.state=='RESUME':
            resumed=True
    assert held and held[-1]-held[0]>=1.9
    assert resumed and m.armed and m.stops==m.resumes==1 and x>sign_x+3.


def test_near_conflict_is_not_startup_dropout():
    m=armed('debug_straight')
    lane=empty(.1)
    lane.metric='AMBIGUOUS_CORRIDOR'
    m.observe_lane(lane)
    assert not m.armed and m.reason=='AMBIGUOUS_CORRIDOR'


def test_bad_sensor_values_and_competing_signs():
    m=armed('debug_straight')
    m.odom(.1,0.,0.,0.,math.nan)
    assert not m.armed and m.reason=='INVALID_ODOMETRY'
    m=armed('wait_lane')
    for i in range(1,14):
        feed(m,i*.1,path=observed,signs=[(5.,-1.5),(8.,-1.9)])
    assert m.handoff and m.stops==0 and m.event_station is None

def test_near_field_occlusion_preserves_measured_stop_distance():
    m=armed('debug_straight')
    m.scan(.05,2.,obstacle=2.)
    for i in range(1,100):
        # Low obstacle no longer returns points as the car approaches.
        feed(m,.1*i,.02*i,.2)
        if not m.armed: break
    assert 1.3 < m.travel < 1.6
    assert m.reason=='OBSTACLE_IN_STOPPING_SPACE'

def test_camera_frames_on_same_lidar_scan_do_not_confirm_a_sign():
    m=armed('debug_straight')
    for t,scan in ((.1,.1),(.12,.1),(.14,.1)):
        m.observe_lane(empty(t)); m.objects(t,[(5.,-2.,scan)],0.)
    assert m.event_station is None and len(m.sightings)==1
    m.objects(.16,[],0.)
    for t in (.2,.3):
        m.observe_lane(empty(t)); m.objects(t,[(5.,-2.,t)],0.)
    assert m.event_station==5.


def test_cache_output_caps_previous_cruise_and_tapers_before_expiry():
    from dataclasses import replace
    m=HighbayMission(profile='marked_lap',recover_lane=True,adaptive=True,max_speed=.2)
    lane=lambda t:replace(observed(t),epoch='ego')
    feed(m,0.,path=lane)
    assert m.arm(0.)[0]
    for i in range(1,101):
        feed(m,i/20.,path=lane)
    assert m.out_speed>.15
    cached=lambda t:replace(lane(t),mode='predicted_cached_path',speed=.1)
    for i in range(101,161):
        feed(m,i/20.,path=cached)
        assert 0.<=m.out_speed<=.1
    assert m.last_measured_lane==5. and m.out_speed==0.


def test_marked_lap_stops_for_positive_hit_even_without_ground_evidence():
    m = HighbayMission('wait_lane', profile='marked_lap')
    for t in (0.,.1,.2):
        feed(m,t,path=observed)
    assert m.arm(.2)[0]
    m.scan(.21,None,.15)
    assert not m.armed and m.reason == 'OBSTACLE_IN_STOPPING_SPACE'


def test_marked_lane_waits_for_same_epoch_three_frames_and_new_path_scan():
    from dataclasses import replace
    m = HighbayMission(profile='marked_lap', recover_lane=True)
    lane = lambda t:replace(observed(t),epoch='known')
    feed(m,0.,path=lane)
    assert m.arm(0.)[0]
    for k in range(1,4):
        feed(m,k*.1,path=lane)
    assert m.handoff
    m.event_station=3.
    m.pending_zero(.4,.4)
    assert m.tick(.39)==(0.,0.) and m.armed
    m.observe_lane(replace(empty(.4),epoch='known',metric='CENTER_TEMPORAL_DISAGREEMENT'))
    m.scan(.4,None,missing_path=True)
    assert m.tick(.4)==(0.,0.) and m.event_station==3.
    for t in (.41,.41,.42):
        m.observe_lane(lane(t))
        assert m.tick(t)==(0.,0.)
    assert m.recovery_count==2
    m.observe_lane(lane(.43))
    assert m.tick(.43)==(0.,0.)
    m.scan(.44,10.,path_stamp=.43)
    assert m.tick(.44)[0]>0. and m.state=='STOP_APPROACH'
    m.pending_zero(.45,.45)
    m.observe_lane(replace(empty(.45),epoch='known'))
    for i in range(46, 56):
        t=i/100.
        m.observe_lane(replace(observed(t),epoch='other'))
        assert m.tick(t)==(0.,0.) and m.armed
        assert m.reason=='LANE_IDENTITY_RECONFIRM_REQUIRED'
    assert m.recovery_count==0 and m.event_station==3.


def test_incomplete_zero_frame_never_resumes_with_unrelated_positive_request():
    m=HighbayMission(profile='marked_lap',recover_lane=True)
    from dataclasses import replace
    same=lambda stamp: replace(observed(stamp),epoch='ego')
    feed(m,0.,path=same)
    assert m.arm(0.)[0]
    for k in range(1,4):
        feed(m,.1*k,path=same)
    m.pending_zero(.4,.4)
    m.observe_lane(same(.41))
    assert m.out_speed==0. and m.armed and m.wait_lane_recovery
    assert m.recovery_count==1
    m.observe_lane(same(.41))
    assert m.recovery_count==1

def test_stop_range_mode_requires_fresh_transport_and_confirmed_sign_distance():
    m = HighbayMission(profile='marked_lap',lidar_mode='stop-range')
    feed(m, 0., path=observed, space=None)
    assert m.arm(0.)[0]
    for n in range(1,5):
        feed(m,n/10.,path=observed,space=None)
    assert m.out_speed>0 and m.handoff
    for n in range(5,8):
        t=n/10.
        m.odom(t,0.,0.,0.,0.)
        m.scan(t,None)
        m.observe_lane(observed(t))
        m.objects(t,[],m.travel,near_sign_unranged=True)
        m.tick(t)
    assert m.armed and m.range_wait and m.out_speed==0
    feed(m,.8,path=observed,space=None)
    assert m.range_wait
    for n in range(9,12):
        feed(m,n/10.,path=observed,space=None,signs=[(6.,-1.5)])
    assert not m.range_wait and m.event_station is not None
    for n in range(12,21):
        t=n/10.
        m.odom(t,0.,0.,0.,0.)
        m.observe_lane(observed(t))
        m.objects(t,[],m.travel)
        m.tick(t)
    assert not m.armed and m.reason=='STALE_SCAN'


def test_gem07_operator_readiness_requires_distinct_continuous_frames():
    from sly_lane_following.m4_mission import LaneStartWindow
    window = LaneStartWindow()
    for n in range(11):
        t = n / 10
        window.observe(observed(t), t + .125)
        if n < 10:
            assert window.blocker(t + .125) == 'WAIT_STABLE_LANE'
    assert window.blocker(1.125) == ''
    assert window.blocker(1.501) == 'STALE_LANE'
    # A new receipt must catch expiry even if no readiness poll ran in the gap.
    window.observe(observed(1.4), 1.54)
    assert window.blocker(1.54) == 'WAIT_STABLE_LANE'
    for _ in range(6):
        window.observe(observed(1.4), 1.56)
    assert window.frames == 1
    window.observe(empty(1.5), 1.57)
    assert window.frames == 0
    window.observe(observed(1.6), 1.7)
    new = observed(1.7)
    new.epoch = 'new-corridor'
    window.observe(new, 1.8)
    assert window.frames == 1
    window.observe(observed(3.0), 2.8)
    assert window.blocker(2.8) == 'STALE_LANE'


def test_gem07_late_lane_after_arm_still_stops():
    m = HighbayMission('wait_lane', profile='marked_lap', recover_lane=True, lidar_mode='stop-range')
    feed(m, 2., path=observed)
    assert m.arm(2.)[0]
    for t in (2.2, 2.4, 2.501):
        m.odom(t, 0., 0., 0., 0.)
        m.scan(t, None)
        m.objects(t, [], 0.)
        m.tick(t)
    assert (m.state, m.reason) == ('WAIT_LANE_RECOVERY', 'STALE_LANE')
    assert m.armed and m.out_speed == 0.
    # Missing epoch cannot establish same-lane recovery.
    feed(m, 2.55, path=observed)
    assert not m.armed and m.reason == 'LANE_IDENTITY_RECONFIRM_REQUIRED'


def test_rooftop_blind_margin_applies_only_to_positive_path_hits():
    m = HighbayMission('wait_lane', profile='marked_lap', obstacle_blind_margin=1.8)
    for t in (0., .1, .2):
        feed(m, t, path=observed)
    assert m.arm(.2)[0]
    m.scan(.21, 1.7, float("inf"))
    assert m.armed
    m.scan(.22, 1.7, 1.7)
    assert not m.armed and m.reason == 'OBSTACLE_IN_STOPPING_SPACE'
