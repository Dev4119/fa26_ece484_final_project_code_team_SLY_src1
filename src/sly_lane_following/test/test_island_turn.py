import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from sly_lane_following.control import front_to_steering_wheel
from sly_lane_following.gem07_mission import decode_auto_frame
from sly_lane_following.turn_recovery import IslandTurn


def test_connected_end_requires_local_visible_join():
    mask = np.zeros((80,100),np.uint8)
    a, b = (24,30), (56,30)
    cv2.line(mask,a,(35,45),255,2)
    cv2.line(mask,b,(44,45),255,2)
    assert not IslandTurn.connected_cap(mask,a,b)
    cv2.line(mask,(35,45),(44,45),255,2)
    assert IslandTurn.connected_cap(mask,b,a)


def test_follow_current_stripe_stops_at_blank_row():
    mask = np.zeros((60,100),np.uint8)
    mask[5:38,48:53]=255
    mask[40:,48:53]=255
    seed=np.array([[50.,24.],[50.,20.],[50.,12.],[50.,5.]])
    traced=IslandTurn.trace_near_tip(seed,mask)
    assert traced[0].tolist()==[50.,37.]
    assert np.all(mask[np.rint(traced[:,1]).astype(int),np.rint(traced[:,0]).astype(int)])


@pytest.mark.parametrize('side',[-1,1])
def test_stale_or_straight_history_cannot_initialize_turn(side):
    t=IslandTurn()
    path=np.array([[3.,side*.4],[6.,side*2.]])
    for i in range(8):
        t.observe_lane(path,i*33_000_000)
    assert all(s==side for _,s in t.approach)
    assert t.recover({},3_000_000_000,None,None,None) is None
    for i in range(8):
        t.observe_lane(np.array([[3.,0.],[6.,0.]]),4_000_000_000+i*33_000_000)
    assert t.recover({},4_266_000_000,None,None,None) is None


@pytest.mark.parametrize('sign',[-1,1])
def test_gem07_auto_steering_limit_agrees_at_both_interfaces(sign):
    config=Path(__file__).resolve().parents[1]/'config'
    vehicle=yaml.safe_load((config/'e4_gem07.yaml').read_text())
    visual=yaml.safe_load((config/'e4_pure_pursuit.yaml').read_text())
    limit=vehicle['max_front_steering']
    assert visual['max_steering']==limit and vehicle['keyboard_front_steering'] < limit
    assert 22.8 < math.degrees(limit) <= 35
    msg=dict(frame_id='sly_rear_axle_ground', stamp_ns=1, valid=True, vision='OK',
             metric='MODEL_GROUND_PROJECTION', mode='dual', epoch='1', speed=.2,
             path=[[3.,0.],[4.,0.],[5.,0.]], steering_angle=sign*limit)
    assert decode_auto_frame(json.dumps(msg),vehicle['max_speed'],limit)
    assert sign*front_to_steering_wheel(sign*limit)>0
    msg['steering_angle']=sign*(limit+.01)
    with pytest.raises(ValueError,match='AUTO_COMMAND_LIMIT'):
        decode_auto_frame(json.dumps(msg),vehicle['max_speed'],limit)
