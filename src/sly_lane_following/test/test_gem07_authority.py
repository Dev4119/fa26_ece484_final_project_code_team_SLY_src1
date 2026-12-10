"""Offline GEM07 permission, cross-source handback and ranging tests."""
import json
import os
import socket
import unittest
from unittest.mock import patch

from sly_lane_following.gem07_mission import CommandSelection, Gem07Mission, decode_auto_frame
from sly_lane_following.m4_mission import Lane
from sly_lane_following import terminal_permit


def mission(stop=False, lidar='stop-range'):
    return Gem07Mission(profile='marked_lap', lidar_mode=lidar, recover_lane=True, stop_sign=stop, max_speed=.4)


def path(t, offset=0., epoch='1'):
    return Lane(t, .4, .02, 'OK', 'MODEL_GROUND_PROJECTION', 'dual',
                ((3., offset), (4., offset), (5., offset), (6., offset)), epoch)


def observe(m, t, offset=0.):
    m.odom(t, 0., 0., 0., 0.)
    m.observe_lane(path(t,offset), t)


class AuthorityTests(unittest.TestCase):
    def test_one_press_before_path_waits_then_drives_without_scan_or_models(self):
        m = mission()
        m.odom(1., 0., 0., 0., 0.)
        self.assertTrue(m.arm(1.)[0])
        for i in range(25):
            t = 1. + (i+1)*.05
            m.odom(t, 0., 0., 0., 0.)
            self.assertEqual(m.tick(t), (0.,0.))
            self.assertTrue(m.armed)
        for i in range(25):
            t = 2.3 + i*.05
            observe(m, t)
            output = m.tick(t)
        self.assertGreater(output[0], 0)
        self.assertEqual(m.state, 'LANE_TRACK')

    def test_pre_e_start_window_reused_and_stale_evidence_not_reused(self):
        for stale in (True,False):
            m = mission()
            for i in range(25):
                observe(m, 1. + .05*i)
            t = 3. if stale else 2.21
            m.odom(t, 0., 0., 0., 0.)
            self.assertTrue(m.arm(t)[0])
            self.assertEqual(m.tick(t+.01)[0] > 0, not stale)

    def test_high_confidence_but_misaligned_does_not_start(self):
        m = mission()
        for i in range(25):
            observe(m, 1. + .05*i, 2.1)
        self.assertTrue(m.arm(2.2)[0])
        self.assertEqual(m.tick(2.21), (0., 0.))

    def test_manual_absent_vision_and_brake_handback(self):
        m = mission()
        m.odom(1., 0., 0., 0., 0.)
        m.arm(1.)
        select = CommandSelection(.4, .25, .6)
        select.select(1., m, (0.,0.), (), False)
        self.assertEqual(select.select(1.05,m,(0.,0.),{'A'},False)[0],0.)
        speed, angle = select.select(1.1, m, (0.,0.), {'W','D'},False)
        self.assertGreater(speed,0.)
        self.assertEqual(select.select(1.15,m,(.4,.1),(),False)[0],0.)
        self.assertEqual(select.source,'WAIT_HANDBACK_PATH')
        for i in range(25):
            observe(m, 1.2+.05*i)
            m.tick(1.2+.05*i)
        self.assertGreater(select.select(2.4,m,(.4,.1),(),False)[0],0.)
        self.assertEqual(select.select(2.45,m,(.4,.1),{'W'},True), (0.,0.))

    def test_confirmed_stop_kept_after_cloud_loss_and_keyboard_cannot_accelerate(self):
        m = mission(stop=True)
        for i in range(25):
            observe(m, 1.+.05*i)
        self.assertTrue(m.arm(2.2)[0])
        m.tick(2.21)
        for i in range(3):
            t = 2.3+.1*i
            observe(m,t)
            m.scan(t,None)
            m.objects(t,[(4., -1.6,t)],m.travel)
            m.tick(t)
        self.assertIsNotNone(m.event_station)
        station = m.event_station
        for i in range(15):
            t = 2.6+.05*i
            observe(m,t)
            m.tick(t)
        self.assertEqual(m.event_station, station)
        m.travel = station-m.front-.5
        observe(m,3.35)
        auto=m.tick(3.35)
        self.assertEqual(m.state,'STOP_HOLD')
        s=CommandSelection(.4,.25,.6)
        self.assertEqual(s.select(3.35,m,auto,{'W'},False,traffic_blocked=True),(0.,0.))

    def test_missing_range_cannot_create_stop_and_stale_detector_reporting(self):
        m = mission(stop=True)
        for i in range(25):
            t=1.+.05*i
            observe(m,t)
            m.objects(t,[],m.travel,near_sign_unranged=True)
        self.assertFalse(m.range_wait)
        self.assertTrue(m.arm(2.2)[0])
        self.assertGreater(m.tick(2.21)[0],0.)
        for i in range(3):
            stamp=2.22+.01*i
            m.objects(stamp,[(4.,-1.6,stamp)],m.travel)
        self.assertIsNone(m.event_station)
        for i in range(16):
            t=2.25+.05*i
            observe(m,t)
            m.scan(t,None)
            output=m.tick(t)
        self.assertEqual(m.state,'WAIT_STOP_DETECTOR')
        self.assertEqual(output,(0.,0.))
        self.assertTrue(m.armed)

    def test_event_protects_during_stale_lane_reauth_and_release(self):
        m = mission(stop=True)
        for i in range(25):
            observe(m,1.+i*.05)
        m.arm(2.2)
        m.tick(2.21)
        m.event_station = m.front+.5  # already at the stopping point
        selection = CommandSelection(.4,.25,.6)
        for i in range(430):
            t = 2.25+.05*i
            m.odom(t,0.,0.,0.,0.)
            auto = m.tick(t)
            selected = selection.select(t,m,auto,{'W'},False, traffic_blocked=m.state=='STOP_HOLD')
            self.assertEqual(selected[0],0.)
            self.assertIsNotNone(m.event_station)
        self.assertTrue(m.auto_reauth)
        self.assertTrue(m.armed)
        self.assertEqual(m.resumes,0)
        self.assertTrue(m.resume(t))
        for i in range(30):
            n = t+.05*(i+1)
            observe(m,n)
            m.tick(n)
        self.assertEqual(m.resumes, 1)
        self.assertTrue(m.armed)

    def test_fresh_clearance_is_mandatory_for_manual_in_explicit_clearance(self):
        m = mission(lidar='clearance')
        m.odom(1., 0., 0., 0., 0.)
        m.arm(1.)
        self.assertEqual(m.manual_blocker(1.),'STALE_SCAN')
        m.scan(1.,None)
        self.assertEqual(m.manual_blocker(1.),'UNCONFIRMED_FORWARD_SPACE')
        m.scan(1.1,10.)
        self.assertEqual(m.manual_blocker(1.1),'UNCONFIRMED_FORWARD_SPACE')

    def test_bad_auto_input_does_not_replace_operator_or_fault_state(self):
        m = mission(stop=True)
        m.invalidate_input('INVALID_AUTO_FRAME')
        self.assertEqual(m.state,'DISARMED')
        m.stop('MANUAL_OVERRIDE')
        m.event_station = 12.
        m.invalidate_input('INVALID_AUTO_FRAME')
        self.assertFalse(m.armed)
        self.assertEqual((m.state,m.reason), ('STOPPED','MANUAL_OVERRIDE'))
        self.assertEqual(m.event_station,12.)

    def test_bad_atomic_frame_rejected(self):
        payload = dict(stamp_ns=10000000,frame_id='sly_rear_axle_ground',valid=True,mode='dual',
                       speed=.2,steering_angle=.1,epoch='1',vision='OK',metric='MODEL_GROUND_PROJECTION',
                       path=[[2.,0],[6.,0.]])
        self.assertEqual(decode_auto_frame(json.dumps(payload),.4,.25).speed,.2)
        no_image = dict(payload,stamp_ns=0,valid=False,speed=0.,steering_angle=0.,path=[],metric='NO_IMAGE')
        self.assertIsNone(decode_auto_frame(json.dumps(no_image),.4,.25))
        for key,bad in [('frame_id','camera'),('stamp_ns',-1),('speed',.5),('valid',False),('path',[[3.,float('nan')]])]:
            with self.assertRaises(ValueError):
                decode_auto_frame(json.dumps(dict(payload,**{key:bad})),.4,.25)


class OperatorSocketTests(unittest.TestCase):
    def test_key_up_brake_focus_and_fresh_permit(self):
        with patch.object(terminal_permit, 'operator_address', lambda: '\0sly-op-test-'+str(os.getpid())):
            link=terminal_permit.OperatorLink()
            try:
                with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as client:
                    arm=lambda:(True,'accepted')
                    client.connect(terminal_permit.operator_address())
                    client.sendall(terminal_permit.packet('START'))
                    self.assertIsNone(link.poll(arm,lambda:(True,'OK')))
                    self.assertTrue(client.recv(80).startswith(b'OK'))
                    for act in ['KEYS:W','KEYS:','BRAKE','KEYS:']:
                        client.sendall(terminal_permit.packet(act))
                    link.poll(arm,lambda:(True,'OK'))
                    self.assertFalse(link.keys)
                    self.assertTrue(link.braked)
                    client.sendall(terminal_permit.packet('RESUME'))
                    link.poll(arm,lambda:(False,'MOVING'))
                    self.assertTrue(link.braked)
                    self.assertEqual(client.recv(80), b'RESUME_REFUSED MOVING')
                    client.sendall(terminal_permit.packet('RESUME'))
                    link.poll(arm,lambda:(True,'OK'))
                    self.assertEqual(client.recv(80), b'RESUMED')
                    self.assertFalse(link.braked)
                    client.sendall(b'STOP')
                    self.assertEqual(link.poll(arm,lambda:(True,'OK')),'OPERATOR_STOP')
                    self.assertFalse(link.connected())
            finally:
                link.close()
