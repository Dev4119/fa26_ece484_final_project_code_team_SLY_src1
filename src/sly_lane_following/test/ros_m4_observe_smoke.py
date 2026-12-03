"""Exercise the field CLI on CPU using actual deployed networks and synthetic inputs."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='96':
    raise RuntimeError('Use the network-isolated Humble acceptance container, domain 96')

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from pacmod2_msgs.msg import VehicleSpeedRpt, GlobalRpt, SystemRptFloat, SystemRptInt

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
from e4_streams import SENSORS,TYPES,PAC_CMDS


def main(out,manual=False):
    out.mkdir(parents=True)
    rclpy.init()
    n=Node('observe_smoke_sensors')
    pubs={t:n.create_publisher(TYPES[t],t,qos_profile_sensor_data if t in SENSORS[:3] else 10) for t in SENSORS}
    messages={}
    img=Image(height=480,width=768,encoding='bgr8',step=2304,data=bytes([90])*(768*480*3))
    info=CameraInfo(height=480,width=768,k=[500.,0.,384.,0.,500.,240.,0.,0.,1.],distortion_model='plumb_bob',d=[0.]*5)
    cloud=create_cloud_xyz32(Header(frame_id='os_lidar'),np.array([[3.,0.,-2.]],'float32'))
    if manual:
        from pacmod2_msgs.msg import GlobalCmd,SystemCmdFloat,SystemCmdInt,PositionWithSpeed
        from sensor_msgs.msg import Joy
        types=[GlobalCmd,PositionWithSpeed,SystemCmdFloat,SystemCmdFloat,SystemCmdInt]
        # Isolated joystick surrogate owns every outlet throughout the run.
        manual_cmds=[n.create_publisher(typ,t,10) for t,typ in zip(PAC_CMDS,types)]
        joy=n.create_publisher(Joy,'/joy',10)
    stamp_ns=set()
    def on_objects(m):
        stamp_ns.add(m.header.stamp.sec*10**9+m.header.stamp.nanosec)
    n.create_subscription(DiagnosticArray,'/sly/objects/observations',on_objects,qos_profile_sensor_data)
    n.create_subscription(DiagnosticArray,'/sly/lane/footprint_status',lambda m:messages.update(footprint=m.status[0].message),5)
    n.create_subscription(DiagnosticArray,'/sly/control/status',lambda m:messages.update(status=m.status[0].message),5)
    nodes=set()
    with (out/'cli.log').open('w') as log:
        cmd=['bash',str(ROOT/'scripts/e4.sh'),'stack','--observe','--device','cpu','--model','night','--diagnostics']
        if manual:
            cmd[2:4]=['perception']
        recorder=None
        child=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,SLY_SESSION_DIR=str(out)))
        try:
            deadline=time.monotonic()+65
            next_input=0.
            while time.monotonic()<deadline and child.poll() is None:
                rclpy.spin_once(n,timeout_sec=.02)
                assert all(n.count_publishers(t)==int(manual) for t in PAC_CMDS)
                if manual:
                    assert n.count_publishers('/sly/control/request')==0 and n.count_publishers('/sly/session/ready')==0
                    assert '/sly/control/enable' not in dict(n.get_service_names_and_types())
                    if recorder is None and 'footprint' in messages:
                        recorder=subprocess.Popen(['bash',str(ROOT/'scripts/e4.sh'),'record','fusion','--add','/joy'],
                            stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ,SLY_SESSION_DIR=str(out)))
                        record_started=time.monotonic()
                if time.monotonic()<next_input:
                    continue
                next_input=time.monotonic()+.12
                stamp=n.get_clock().now().to_msg()
                h=Header(stamp=stamp,frame_id='oak_rgb_camera_optical_frame')
                img.header=info.header=h
                cloud.header.stamp=stamp
                # Supply intrinsics before the RGB callback, as independent DDS
                # topics are not an atomic pair. The object node uses a 100ms match.
                for t,msg in zip(SENSORS[1:],[info,cloud,VehicleSpeedRpt(vehicle_speed_valid=True),GlobalRpt(),
                                               SystemRptFloat(),SystemRptFloat(),SystemRptInt(output=2)]):
                    msg.header.stamp=stamp
                    pubs[t].publish(msg)
                time.sleep(.01)
                pubs[SENSORS[0]].publish(img)
                if manual:
                    joy.publish(Joy(header=h))
                    for pub,typ in zip(manual_cmds,types):
                        cmd_msg=typ()
                        cmd_msg.header.stamp=stamp
                        pub.publish(cmd_msg)
                nodes.update(n.get_node_names())
                ready=(('footprint' in messages and recorder is not None and time.monotonic()-record_started>5)
                       if manual else {'footprint','status'}<=messages.keys())
                if len(stamp_ns)>=8 and ready:
                    break
        finally:
            if recorder is not None:
                recorder.send_signal(signal.SIGINT)
                assert recorder.wait(timeout=30)==0
                assert child.poll() is None
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            child.wait(timeout=45)
            n.destroy_node()
            rclpy.try_shutdown()
    expected={'footprint'} if manual else {'footprint','status'}
    assert child.returncode==0 and len(stamp_ns)>=8 and expected<=messages.keys(),(child.returncode,len(stamp_ns),messages)
    events=list(out.glob('gem07_*/events.jsonl'))
    assert len(events)==1 and 'INPUTS_FRESH' in events[0].read_text()
    assert not list(out.glob('gem07_*/bag'))
    assert 'sly/lane/nominal_body' in next(out.glob('gem07_*/diagnostics.jsonl')).read_text()
    if manual:
        import sqlite3
        db=next(out.glob('record_fusion_*/bag/*.db3'))
        with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as con:
            recorded=dict(con.execute('SELECT name,COUNT(messages.id) FROM topics LEFT JOIN messages ON topics.id=messages.topic_id GROUP BY name'))
        for topic in (*SENSORS,*PAC_CMDS,'/joy','/sly/lane/status','/sly/lane/local_path','/sly/objects/observations'):
            assert recorded.get(topic,0)>0,(topic,recorded)
        assert 'status' not in messages
        messages['recorded']=recorded
    result=dict(passed=True,manual_joystick_surrogate=manual,model='night',device='cpu',object_frames=len(stamp_ns),actuator_publishers=0,
                expected_input='synthetic_unmarked',messages=messages,nodes=sorted(nodes))
    (out/'acceptance.json').write_text(json.dumps(result,indent=2))
    print(result)


if __name__=='__main__':
    main(Path(sys.argv[1]),'--manual' in sys.argv[2:])
