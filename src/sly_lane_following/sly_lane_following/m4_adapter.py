"""Opt-in simulation mission adapter; inherits the one Ackermann outlet and service."""
from collections import deque
import math
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from .adapter import Adapter
from .m4_mission import FRONT, HighbayMission, Lane


def seconds(stamp):
    return stamp.sec + 1e-9*stamp.nanosec


def scan_evidence(cloud):
    """Sim VLP-16 covering the launch corridor; an empty point cloud is unknown.

    Ground or obstacle returns must cover all five front sectors. This check is specific to the surveyed flat Highbay test scene;
    a 16-ring roof lidar does not observe every low near-field obstruction.
    """
    from sensor_msgs_py import point_cloud2
    if cloud.header.frame_id.split('::')[-1] != 'velodyne_link':
        return None, None
    points = point_cloud2.read_points(cloud, field_names=['x','y','z']).reshape(-1)
    # top_rack_joint and velodyne_joint rotations cancel in the GEM description.
    x = points['x'] - .12172
    y = points['y']
    z = points['z'] + 1.9881  # metres above nominal wheel contact plane
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (x > FRONT)
    ahead = valid & (np.abs(y) < 1.0)
    hit = ahead & (z > .12) & (z < 2.3)
    obstacle = float(np.min(x[hit])-FRONT) if np.any(hit) else math.inf
    obstacle = max(0., obstacle)
    # Confirm positive coverage using physical returns. Missing rays never imply clear.
    ground = ahead & (x < FRONT+15.) & (np.abs(z) < .18)
    # A solid obstacle can occlude ALL ground behind it. Its face also confirms
    # rays were received in that sector; the usable corridor ends at the face.
    evidence = ground | (hit & (x < FRONT+15.))
    edges = np.linspace(-1., 1., 6)
    horizons = []
    for left, right in zip(edges, edges[1:]):
        sector = evidence & (y >= left) & (y < right)
        if np.count_nonzero(sector) < 2:
            return None, obstacle
        horizons.append(float(np.max(x[sector])-FRONT))
    return min(obstacle, *horizons), obstacle


def clearance_from_scan(cloud):
    return scan_evidence(cloud)[0]


class HighbayAdapter(Adapter):
    def __init__(self):
        super().__init__(mission_adapter=True)
        mode = self.get_parameter('start_mode').value
        budget = self.declare_parameter('debug_distance_m', 20.).value
        self.diagnostics = self.declare_parameter('diagnostics', False).value
        lidar_mode = self.declare_parameter('lidar_mode', 'clearance').value
        if lidar_mode == 'stop-range' and self.platform != 'e4':
            raise ValueError('STOP-only ranging is a GEM07 marked-course profile')
        geometry={}
        if self.platform=='e4':
            geometry=dict(recover_lane=self.profile=='marked_lap',front=float(self.cfg.get('front_from_base_m',1.835)),
                          rear=float(self.cfg.get('rear_axle_to_base_m',1.2904)),
                          sign_to_line=float(self.cfg.get('sign_to_line_m',0.)),zero_speed_tolerance=0.)
        self.mission = HighbayMission(mode, budget, profile=self.profile,
                                      max_speed=1. if self.adaptive else self.cfg.get('max_speed',.2),
                                      adaptive=self.adaptive, lidar_mode=lidar_mode, **geometry)
        self.terminal_link=None
        if self.platform=='e4' and self.operator_input=='terminal' and not self.dry:
            from .terminal_permit import TerminalLink
            self.terminal_link=TerminalLink()
        self.source_timing={}
        self.scan_audit={}
        self.cloud_processing_ms=None
        self.session_stamp=-math.inf
        self.separate=self.declare_parameter('independent_recorder',False).value
        if self.platform=='e4':
            self.create_subscription(Header,'/sly/session/ready' if self.separate else '/sly/session/recording',self.on_session,5)
        self.frames = {}
        self.travel_history = deque(maxlen=250)
        self.create_subscription(Path, '/sly/lane/local_path', self.on_path, 10)
        self.create_subscription(DiagnosticArray, '/sly/lane/status', self.on_lane_status, 10)
        scan_qos=(QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)
                  if self.platform=='sim' else qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/ouster/points' if self.platform=='e4' else '/scan/points', self.on_cloud, scan_qos)
        self.create_subscription(DiagnosticArray, '/sly/objects/observations', self.on_objects, 10)
        self.get_logger().info(f'{self.platform} mission adapter, {self.profile}, {mode}')

    def remember_timing(self,name,stamp):
        if not self.diagnostics:
            return
        receipt=self.now()
        wall=time.monotonic()
        previous=self.source_timing.get(name)
        self.source_timing[name]=(stamp,receipt,wall,
                                  stamp-previous[0] if previous else 0.,
                                  receipt-previous[1] if previous else 0.,
                                  wall-previous[2] if previous else 0.)

    def add_lane(self, header, key, value):
        # LaneNode sends three messages for the same image; never mix two frames.
        stamp = header.stamp.sec*1000000000+header.stamp.nanosec
        if self.mission.lane and stamp*1e-9 <= self.mission.lane.stamp:
            return
        row = self.frames.setdefault(stamp, {})
        row[key] = value
        if all(k in row for k in ('cmd','status','path')):
            vision,metric,mode,epoch = row['status']
            lane = Lane(stamp*1e-9, *row['cmd'], vision,metric,mode,row['path'],epoch)
            self.remember_timing('lane',lane.stamp)
            self.mission.observe_lane(lane)
            self.frames = {s: r for s,r in self.frames.items() if s > stamp}
        elif len(self.frames) > 12:
            del self.frames[min(self.frames)]

    def on_session(self, msg):
        stamp=seconds(msg.stamp)
        if msg.frame_id=='GEM07' and -.05<=self.now()-stamp<=.5:
            self.session_stamp=stamp

    def on_speed(self, msg):
        super().on_speed(msg)
        self.remember_timing('odom',seconds(msg.header.stamp))
        m=self.mission
        if not math.isfinite(self.feedback_time):
            if m.armed:
                m.stop('INVALID_VEHICLE_SPEED')
            return
        stamp=seconds(msg.header.stamp)
        if stamp<=m.odom_stamp:
            return
        x=m.pose[0] if m.pose else 0.
        if m.pose and stamp-m.odom_stamp<=.5:
            x+=(stamp-m.odom_stamp)*(self.speed+m.speed)*.5
        m.odom(stamp,x,0.,0.,self.speed)
        self.travel_history.append((stamp,m.travel))

    def on_request(self, msg):
        if self.platform=='e4' and self.mission.armed and (msg.drive.speed>self.gate.max_speed+1e-6 or abs(msg.drive.steering_angle)>self.gate.max_steering+1e-6):
            self.mission.stop('COMMAND_LIMIT')
        if self.mission.armed and self.mission.handoff and msg.drive.speed <= 0:
            stamp = (msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec)*1e-9
            self.mission.pending_zero(stamp,self.now())
        self.add_lane(msg.header, 'cmd', (msg.drive.speed, msg.drive.steering_angle))

    def on_path(self, msg):
        points = tuple((p.pose.position.x, p.pose.position.y) for p in msg.poses)
        self.add_lane(msg.header, 'path', points if msg.header.frame_id=='sly_rear_axle_ground' else ())

    def on_lane_status(self, msg):
        statuses = {s.name:s for s in msg.status}
        vision, metric = statuses.get('sly/lane/vision'), statuses.get('sly/lane/metric_path')
        if vision and metric:
            fields = {kv.key:kv.value for kv in vision.values}
            self.add_lane(msg.header, 'status', (vision.message, metric.message,
                                                 fields.get('observation_mode', 'invalid'),
                                                 fields.get('corridor_epoch')))

    def on_odom(self, msg):
        self.remember_timing('odom',seconds(msg.header.stamp))
        position, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        stamp = seconds(msg.header.stamp)
        self.mission.odom(stamp, position.x, position.y, yaw, msg.twist.twist.linear.x)
        if not self.travel_history or stamp > self.travel_history[-1][0]:
            self.travel_history.append((stamp, self.mission.travel))

    def on_cloud(self, msg):
        self.remember_timing('scan',seconds(msg.header.stamp))
        start=time.monotonic()
        self.scan_audit.clear()
        missing_path=False
        path_stamp=None
        try:
            if self.mission.lidar_mode == 'stop-range':
                # Check the Ouster stream without computing any road/ground score.
                from .stop_range import _MOUNTS, _points
                if msg.header.frame_id.lstrip('/') != _MOUNTS['e4'][0]:
                    raise ValueError('SCAN_FRAME_MISMATCH')
                xyz, _ = _points(msg)
                if not np.any(np.isfinite(xyz).all(axis=1) & (np.abs(xyz).max(axis=1) > .01)):
                    raise ValueError('SCAN_NO_VALID_RETURNS')
                self.mission.scan(seconds(msg.header.stamp), None)
                self.cloud_processing_ms = (time.monotonic()-start)*1000
                return
            if self.profile=='marked_lap':
                from .m4_path_scan import path_clearance
                m=self.mission
                path=m.lane.path if m.lane else ()
                if path:
                    path_stamp=m.lane.stamp
                elif m.wait_lane_recovery:
                    from .stop_range import _MOUNTS, _points
                    if msg.header.frame_id.lstrip('/')==_MOUNTS[self.platform][0]:
                        xyz,_=_points(msg)
                        missing_path=len(xyz)>0 and bool(np.isfinite(xyz).all(axis=1).any())
                clearance,obstacle=path_clearance(msg,path,self.platform,m.front,m.rear,self.scan_audit if self.diagnostics else None)
            else:
                clearance, obstacle = scan_evidence(msg)
        except (ValueError, TypeError, KeyError, IndexError, AssertionError):
            if self.mission.lidar_mode == 'stop-range':
                if self.mission.armed:
                    self.mission.stop('INVALID_RANGE_SCAN')
                self.mission.scan_stamp = -math.inf
                return
            clearance, obstacle = None, None
        self.mission.scan(seconds(msg.header.stamp), clearance, obstacle,missing_path=missing_path,path_stamp=path_stamp)
        self.cloud_processing_ms=(time.monotonic()-start)*1000.

    def on_objects(self, msg):
        stamp = seconds(msg.header.stamp)
        self.remember_timing('objects',stamp)
        if not -.05 <= self.now()-stamp <= .5:
            return
        signs = []
        near_sign_unranged = False
        for obj in msg.status:
            fields = {kv.key:kv.value for kv in obj.values}
            if obj.name != 'stop sign':
                continue
            try:
                if fields.get('valid','').lower() != 'true':
                    # Apparent size is a warning, never a substitute for metric range.
                    near_sign_unranged |= (float(fields.get('box_height_fraction', 0)) >= .08
                                           and float(fields.get('face_red_fraction') or 0) >= .16)
                    continue
                signs.append((float(fields['forward_m']), float(fields['lateral_m']),
                              int(fields['range_scan_stamp_ns'])*1e-9))
            except (KeyError, ValueError):
                continue
        travel = None
        if self.travel_history:
            measurements = list(self.travel_history)
            if measurements[0][0]-.05 <= stamp <= measurements[-1][0]+.05:
                t,s = zip(*measurements)
                travel = float(np.interp(stamp,t,s))
        self.mission.objects(stamp, signs, travel, near_sign_unranged=near_sign_unranged)

    def permission_held(self):
        if self.operator_input=='terminal':
            return bool(self.terminal_link and self.terminal_link.connected())
        return super().permission_held()

    def arm_from_terminal(self):
        from std_srvs.srv import SetBool
        res=self.handle_enable(True,SetBool.Response(),local_start=True)
        return res.success,res.message

    def on_enable(self, req, res):
        return self.handle_enable(req.data,res)

    def handle_enable(self, enable, res, *, local_start=False):
        if not enable:
            if self.mission.state!='STOPPED':
                self.mission.stop('OPERATOR_STOP')
            res.success, res.message = True, self.mission.reason
        elif self.operator_input=='terminal' and not local_start:
            res.success,res.message=False,'USE_LOCAL_TERMINAL_ENABLE'
        elif local_start and (self.mission.lane is None or self.mission.lane.error()):
            res.success,res.message=False,'WAIT_FOR_CURRENT_LANE'
        elif self.dry or self.competing():
            res.success, res.message = False, 'OBSERVE_ONLY_OR_COMPETING'
        elif self.platform=='e4' and (self.ever_armed or self.enabled_report or self.gear!=2):
            res.success,res.message=False,'REQUIRE_DISABLED_NEUTRAL'
        else:
            fault=self.physical_fault() if self.platform=='e4' else ''
            if fault:
                res.success,res.message=False,fault
            else:
                res.success, res.message = self.mission.arm(self.now())
                if res.success and self.platform=='e4':
                    self.ever_armed=self.gate.enabled=True
                    self.set_e4_state('ENABLING')
        return res

    def physical_fault(self):
        flags=self.flags()
        if flags['override']:
            return 'MANUAL_OVERRIDE'
        if flags['competing']:
            return 'COMPETING_PUBLISHER'
        if self.hardware_fault:
            return self.hardware_fault
        if not 0<=self.age_clock()-self.feedback_time<=.5:
            return 'STALE_VEHICLE_SPEED'
        if not -.05<=self.now()-self.session_stamp<=.5:
            return 'SESSION_INPUTS_UNAVAILABLE' if self.separate else 'SESSION_RECORDING_UNAVAILABLE'
        return ''

    def tick(self):
        m = self.mission
        if self.terminal_link:
            withdrawn=self.terminal_link.poll(self.arm_from_terminal)
            if withdrawn and m.armed:
                m.stop(withdrawn)
        competing = self.competing()
        fault=self.physical_fault() if self.platform=='e4' else ('COMPETING_PUBLISHER' if competing else '')
        if fault and m.armed:
            m.stop(fault)
        if self.platform=='e4' and competing:
            self.ever_armed=False
            self.e4_state='RELEASED'
        m.terminal_limit=self.terminal_limit
        speed, steering = m.tick(self.now())
        if not self.dry and not competing:
            if self.platform=='sim':
                self.pubs['sim'].publish(AckermannDrive(speed=float(speed), steering_angle=float(steering)))
            elif self.ever_armed:
                if not m.armed:
                    self.gate.disarm(m.reason)
                self.send_e4(speed,steering)
                if m.armed and not self.gate.enabled:
                    m.stop(self.gate.reason)
        values = dict(enabled=m.armed, state=m.state, reason=m.reason, speed=speed,
                      steering=steering, actual_speed=m.speed, travel_m=m.travel,
                      handoff=m.handoff, stop_count=m.stops, resume_count=m.resumes)
        if self.platform=='e4':
            values.update(e4_state=self.e4_state,operator_permission=self.permission_held(),
                          operator_input=self.operator_input,keyboard_session=self.keyboard_session,
                          hardware_fault=fault)
            values['inputs_fresh' if self.separate else 'recording_fresh']=self.now()-self.session_stamp<=.5
            if self.separate and not m.armed:
                # Display blockers in the order an operator can address them before
                # opening the permit terminal. The physical permit check still runs on enable.
                readiness_fault='' if fault=='TERMINAL_LOST' and not self.ever_armed else fault
                values['readiness_reason']=(
                    readiness_fault or ('SESSION_INPUTS_UNAVAILABLE' if not values['inputs_fresh'] else '')
                    or (m.lane.error() if m.lane else 'WAIT_FOR_CURRENT_LANE') or m.health(self.now())
                    or ('STOP_RANGE_REQUIRED' if m.range_wait else '')
                    or ('REQUIRE_DISABLED_NEUTRAL' if self.enabled_report or self.gear!=2 else '')
                    or ('VEHICLE_MOVING' if abs(m.speed)>=.05 else '')
                    or ('OBSERVE_ONLY' if self.dry else 'AWAIT_OPERATOR'))
        if self.adaptive:
            values.update(command_acceleration=m.acceleration,command_jerk=m.jerk)
        values.update(lidar_mode=m.lidar_mode, stop_range_wait=m.range_wait, event_station_m=m.event_station, dry_run=self.dry,
                      hold_duration_s=m.hold_duration,observed_zero_speed_mps=m.stop_zero_speed,
                      zero_speed_tolerance_mps=m.zero_speed_tolerance)
        if self.diagnostics:
            now=self.now()
            for name,timing in self.source_timing.items():
                stamp,rx,wall,source_gap,arrival_gap,wall_gap=timing
                for field,value in (('stamp',stamp),('source_age_s',now-stamp),('receipt_age_s',now-rx),
                                    ('source_gap_s',source_gap),('receipt_gap_s',arrival_gap),
                                    ('receipt_wall_gap_s',wall_gap)):
                    values[name+'_'+field]=value
            values.update(self.scan_audit)
            values.update(scan_process_ms=self.cloud_processing_ms,scan_clearance_m=m.clearance, sign_station_m=m.event_station,
                          steady_lane_frames=m.lane_count, lane_reason=m.lane.metric if m.lane else 'NONE')
        row = DiagnosticStatus(name='sly/control', hardware_id=self.platform, message=m.reason or m.state,
                               level=DiagnosticStatus.OK if m.armed else DiagnosticStatus.WARN,
                               values=[KeyValue(key=k,value=str(v)) for k,v in values.items()])
        msg = DiagnosticArray(status=[row])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(msg)


def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node = HighbayAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.platform=='e4':
            node.mission.stop('SHUTDOWN_STOP')
            node.shutdown_e4()
        elif rclpy.ok() and not node.dry and not node.competing():
            node.pubs['sim'].publish(AckermannDrive(speed=0., steering_angle=0.))
        if node.terminal_link:
            node.terminal_link.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
