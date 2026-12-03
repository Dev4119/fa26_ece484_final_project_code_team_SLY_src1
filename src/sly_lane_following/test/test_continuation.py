"""Regression coverage for independent perception deadlines and measured path reuse."""
from pathlib import Path
import math

import numpy as np
import pytest
import yaml

from sly_lane_following.e4_continuation import MeasuredPath, front_angle
from sly_lane_following.m4_mission import HighbayMission, Lane


def observation(stamp):
    return Lane(stamp,.2,0.,'VISION_VALID_PIXELS_ONLY','MODEL_GROUND_PROJECTION','single_right',
                tuple((float(x),0.) for x in np.linspace(4.5,6.7,20)),'ego')


def test_stop_detector_outage_preserves_permit_and_does_not_age_fresh_lane():
    mission=HighbayMission('wait_lane',profile='marked_lap',recover_lane=True,lidar_mode='stop-range')
    for i in range(251):
        t=i*.1
        mission.odom(t,0.,0.,0.,0.)
        mission.scan(t,None)
        mission.observe_lane(observation(t))
        if i<5 or i==250:
            mission.objects(t,[],0.)
        if i==0:
            assert mission.arm(t)[0]
        v,_=mission.tick(t)
        if 10<=i<250:
            assert v==0 and mission.armed and mission.state=='WAIT_STOP_DETECTOR'
    assert v>0 and mission.state=='LANE_TRACK'


def test_motion_uses_measured_signed_wheel_and_never_renews_a_prediction():
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/e4_pure_pursuit.yaml').read_text())
    mem=MeasuredPath(cfg)
    mem.camera={'height':720,'width':1280,'K':[800.,0.,640.,0.,800.,360.,0.,0.,1.]}
    wheel=math.radians(21.775*8-.1084*8**2)
    assert front_angle(-wheel)==pytest.approx(math.radians(-8))
    for i in range(71):
        t=round(i*.05,5)
        mem.gear.append((t,3))
        mem.wheel.append((t,wheel))
        assert mem.speed(t,.1)>0
    mem.camera_stamp=3.5
    mem.observe(.5,observation(.5).path,'ego')
    with pytest.raises(ValueError,match='MOTION_CALIBRATION_PENDING'):
        mem.predict(3.5,active=True)
    sample=mem.predict(3.5)
    assert sample['cache_travel_m']==pytest.approx(.3)
    assert 0<sample['cache_pose'][2]<.1 and sample['speed']<=.1
    assert sample['cache_age_s']==3 and abs(sample['lookahead_actual_m'])<=7.
    with pytest.raises(ValueError,match='CACHE_EXPIRED'):
        mem.predict(3.50001)
    mem.gear.append((3.55,2));mem.wheel.append((3.55,wheel))
    assert mem.speed(3.55,0.) is None and mem.reference is None


def test_missing_camera_partner_does_not_reset_or_publish_a_valid_path():
    import rclpy
    from types import SimpleNamespace
    from std_msgs.msg import Header
    from sly_lane_following.node import LaneNode
    events=[]
    detector=object()
    stub=SimpleNamespace(detector=detector,servo=SimpleNamespace(reset=lambda:events.append('reset')),
                         publish=lambda r,h,d:events.append((r,h)))
    header=Header()
    LaneNode.failure(stub,'CAMERA_INFO_MISSING',header)
    assert stub.detector is detector
    assert len(events)==1 and events[0][1] is header
    assert events[0][0]['reason']=='CAMERA_INFO_MISSING' and not events[0][0]['vision_valid']
