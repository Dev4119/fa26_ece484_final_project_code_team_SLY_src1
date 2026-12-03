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


def test_marked_lap_stops_for_positive_hit_even_without_ground_evidence():
    m = HighbayMission('wait_lane', profile='marked_lap')
    for t in (0.,.1,.2):
        feed(m,t,path=observed)
    assert m.arm(.2)[0]
    m.scan(.21,None,.15)
    assert not m.armed and m.reason == 'OBSTACLE_IN_STOPPING_SPACE'
