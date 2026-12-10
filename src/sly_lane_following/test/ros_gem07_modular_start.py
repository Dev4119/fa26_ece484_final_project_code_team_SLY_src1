"""Run only inside a network-isolated Humble container with mock PACMod endpoints."""
import json
import os
from pathlib import Path
import sys
import time


def main(case):
    if not (Path('/.dockerenv').exists() and os.getenv('ROS_DOMAIN_ID') == '96'
            and os.getenv('ROS_LOCALHOST_ONLY') == '1'
            and set(os.listdir('/sys/class/net')) == {'lo'}):
        raise RuntimeError('Requires isolated mock container (only loopback, ROS domain 96)')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import Header, String
    from pacmod2_msgs.msg import (VehicleSpeedRpt, GlobalRpt, SystemRptFloat, SystemRptInt,
                                  GlobalCmd, SystemCmdFloat, SystemCmdInt)
    from sly_lane_following.m4_adapter import HighbayAdapter
    from sly_lane_following.e4_pursuit import PursuitNode
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from e4_operator import OperatorClient

    config = Path(__file__).resolve().parents[1] / 'config/e4_gem07.yaml'
    args = ['--ros-args']
    for name, value in dict(platform='e4', dry_run='false', hardware_config=str(config),
                            operator_input='operator', modular_stack='true', stop_sign=str(case=='range-loss').lower(),
                            mission_profile='marked_lap', start_mode='wait_lane', independent_recorder='true',
                            lidar_mode='stop-range').items():
        args += ['-p', f'{name}:={value}']
    rclpy.init(args=args)
    adapter, tracker = HighbayAdapter(), PursuitNode()
    io = rclpy.create_node('gem07_mock')
    ex = SingleThreadedExecutor()
    for node in (adapter, tracker, io):
        ex.add_node(node)
    bus = dict(enabled=False, brake=0., gear=2, throttle=0., max_throttle=0.)
    state = {}
    events = []

    def remember(key, value):
        bus[key] = value
        bus['max_throttle'] = max(bus['max_throttle'], bus['throttle'])

    for msg_type, topic, key, field in (
        (GlobalCmd, 'global', 'enabled', 'enable'), (SystemCmdFloat, 'brake', 'brake', 'command'),
        (SystemCmdInt, 'shift', 'gear', 'command'), (SystemCmdFloat, 'accel', 'throttle', 'command')):
        io.create_subscription(msg_type, '/pacmod/'+topic+'_cmd',
            lambda m, k=key, f=field: remember(k, getattr(m, f)), 10)
    io.create_subscription(DiagnosticArray, '/sly/control/status',
        lambda msg: state.update({v.key:v.value for v in msg.status[0].values}), 10)
    io.create_subscription(String, '/sly/control/startup_event',
        lambda msg: events.append(json.loads(msg.data)), 32)
    senders = {}
    for topic, msg_type in (
        ('/sly/lane/path_frame', String), ('/sly/session/alive', Header), ('/sly/session/ready', Header),
        ('/pacmod/vehicle_speed_rpt', VehicleSpeedRpt), ('/pacmod/global_rpt', GlobalRpt),
        ('/pacmod/shift_rpt', SystemRptInt), ('/pacmod/steering_rpt', SystemRptFloat),
        ('/pacmod/brake_rpt', SystemRptFloat)):
        senders[topic] = io.create_publisher(msg_type, topic, 8)
    operator = OperatorClient()
    keys = set()
    path_on = case in ('prearmed', 'static')
    def heartbeat():
        stamp = io.get_clock().now().to_msg()
        h = Header(stamp=stamp, frame_id='GEM07')
        for name in ('ready','alive'):
            senders['/sly/session/'+name].publish(h)
        effective = bus['enabled'] and bus['gear']==3 and bus['brake']<=.01
        threshold = .2 if case == 'static' else .01
        measured = .1 if effective and bus['throttle']>threshold else 0.
        for topic, msg in (
            ('global', GlobalRpt(header=h, enabled=bus['enabled'])),
            ('shift', SystemRptInt(header=h, output=bus['gear'])),
            ('steering', SystemRptFloat(header=h, output=0.)),
            ('brake', SystemRptFloat(header=h, output=bus['brake'])),
            ('vehicle_speed', VehicleSpeedRpt(header=h, vehicle_speed=measured, vehicle_speed_valid=True))):
            senders['/pacmod/'+topic+'_rpt'].publish(msg)
        if path_on:
            frame = dict(stamp_ns=stamp.sec*10**9+stamp.nanosec, frame_id='sly_rear_axle_ground',
                         valid=True, image_frame='camera', path=[[2.,0.],[4.,0.],[6.,0.]],
                         mode='dual', epoch='test:1', vision='VISION_VALID_PIXELS_ONLY',
                         metric='MODEL_GROUND_PROJECTION')
            senders['/sly/lane/path_frame'].publish(String(data=json.dumps(frame)))
        operator.tick(keys)
    io.create_timer(.045, heartbeat)

    def until(test, timeout=4.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            ex.spin_once(timeout_sec=.005)
            if test():
                return
        raise AssertionError((case, operator.message, bus, state, [e['event'] for e in events]))

    try:
        until(lambda:state.get('readiness_reason')=='AWAIT_OPERATOR')
        if path_on:
            until(lambda: state.get('auto_readiness')=='PATH_READY')
        operator.enable()
        until(lambda:state.get('permit_latched')=='True')
        if case in ('late-path','range-loss'):
            assert bus['throttle']==0. and state.get('auto_readiness')!='PATH_READY'
            path_on = True
        if case == 'keys':
            keys.add('A')
            until(lambda:state.get('command_source')=='KEYBOARD_STEERING')
            assert bus['max_throttle'] == 0.
            keys.add('W')
            until(lambda:bus['throttle']>.025)
            keys.clear()
            until(lambda:state.get('command_source')=='WAIT_HANDBACK_PATH' and bus['throttle']==0.)
            path_on=True
        until(lambda:any(e['event']=='NONZERO_SPEED_FEEDBACK' for e in events))
        until(lambda:state.get('command_source')=='AUTO' and bus['throttle']>0.)
        assert 0 < bus['max_throttle'] <= .24+1e-6
        if case == 'static':
            assert bus['max_throttle'] > .2
        keys.add('D')
        until(lambda:state.get('command_source')=='KEYBOARD_STEERING' and float(state['steering'])<0.)
        keys.clear()
        until(lambda:state.get('command_source')=='AUTO')
        operator.brake()
        until(lambda:state.get('command_source')=='OPERATOR_BRAKE' and bus['throttle']==0.)
        old_count=len(events)
        # New frames and a released S cannot relaunch the car until E.
        t=time.monotonic()
        until(lambda:time.monotonic()-t>.35)
        assert bus['throttle'] == 0.
        operator.enable()
        until(lambda:len(events)>old_count and bus['throttle']>0.)
        operator.withdraw('U')
        until(lambda:state.get('permit_latched')=='False' and not bus['enabled']
              and bus['gear']==2 and bus['throttle']==0.)
        print(json.dumps(dict(case=case, max_throttle=bus['max_throttle'], events=[e['event'] for e in events],
                              final_gear=bus['gear'], final_enabled=bus['enabled'])))
    finally:
        operator.withdraw('test end')
        adapter.terminal_link.close()
        ex.shutdown()
        for node in (io, tracker, adapter):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main(sys.argv[1])
