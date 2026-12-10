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


@pytest.mark.parametrize('mirror', [False, True])
def test_cap_trace_stops_at_paint_gap_and_works_in_both_directions(mirror):
    yy,xx=np.indices((70,128))
    ridge=30+np.rint(.22*(xx-38))
    mask=np.where((abs(yy-ridge)<=2) & (xx>=20) & (xx<=90),255,0).astype(np.uint8)
    mask[:,63:66]=0
    seed=np.array([[40.,30.],[35.,29.],[28.,28.],[22.,26.]])
    if mirror:
        mask=mask[:,::-1].copy()
        seed[:,0]=mask.shape[1]-1-seed[:,0]
    result=IslandTurn.follow_columns(seed,mask)
    assert result is not None
    added=result[:-len(seed)]
    cols=added[:,0] if not mirror else mask.shape[1]-1-added[:,0]
    assert np.all((cols>40)&(cols<63))
    assert np.all(mask[np.rint(added[:,1]).astype(int),added[:,0].astype(int)])


def test_border_witness_expires_without_fresh_current_paint():
    tracker=IslandTurn()
    tracker.border=(100,'right',7,np.array([[20,20],[24,26],[28,32],[32,38]]))
    assert tracker.follow_border({},200_000_100,None,None,None) is None
    assert tracker.border is None
