"""Opt-in simulation mission adapter; inherits the one Ackermann outlet and service."""
from collections import deque
import json
import math
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from .adapter import Adapter
from .m4_mission import FRONT, HighbayMission, Lane, LaneStartWindow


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
        geometry=dict(recover_lane=self.profile=='marked_lap')
        if self.platform=='e4':
            geometry=dict(recover_lane=self.profile=='marked_lap',front=float(self.cfg.get('front_from_base_m',1.835)),
                          rear=float(self.cfg.get('rear_axle_to_base_m',1.2904)),
                          sign_to_line=float(self.cfg.get('sign_to_line_m',0.)),zero_speed_tolerance=0.)
        if self.platform == 'sim' and self.profile == 'marked_lap':
            geometry['obstacle_blind_margin'] = self.declare_parameter('obstacle_blind_margin_m', 0.).value
        stop_sign = self.declare_parameter('stop_sign',False).value
        mission_type = HighbayMission
        if self.modular_stack:
            if self.platform != 'e4' or self.operator_input != 'operator':
                raise ValueError('Modular control requires GEM07 operator input')
            from .gem07_mission import Gem07Mission
            mission_type = Gem07Mission
            geometry['stop_sign'] = stop_sign
        self.mission = mission_type(mode, budget, profile=self.profile,
                                      max_speed=self.declare_parameter('mission_speed_limit',1.).value if self.adaptive else self.cfg.get('max_speed',.2),
                                      adaptive=self.adaptive, lidar_mode=lidar_mode, **geometry)
        self.last_preview = {}
        self.turn_masks = {}
        self.pending_fused_lane = None
        self.measured_path = None
        if self.profile == 'marked_lap':
            from ament_index_python.packages import get_package_share_directory
            from pathlib import Path as FilePath
            from .geometry import load_control_config
            from .e4_continuation import MeasuredPath, subscribe, subscribe_camera
            filename = 'e4_pure_pursuit.yaml' if self.platform=='e4' else 'sim_pure_pursuit.yaml'
            cfg_path = FilePath(get_package_share_directory('sly_lane_following'))/'config'/filename
            control_config = load_control_config(cfg_path)
            self.measured_path = MeasuredPath(control_config)
            if self.modular_stack:
                from .gem07_mission import CommandSelection
                field_config = self.declare_parameter('turn_field_config','').value
                if field_config:
                    from sly_lane_interfaces.msg import StampedLaneMask
                    from .geometry import GroundProjector
                    from .turn_handback import TurnHandback
                    field = load_control_config(field_config)
                    if field.get('field_island_turn'):
                        self.turn_projector = GroundProjector(field)
                        self.mission.turn = TurnHandback(float(field['field_width_m']))
                        self.create_subscription(StampedLaneMask,'/sly/lane/evidence',self.on_turn_paint,2)
                manual_limit = min(self.gate.max_steering, self.cfg.get('keyboard_front_steering', self.gate.max_steering))
                self.selection = CommandSelection(self.gate.max_speed, manual_limit, control_config['steering_rate'])
            if self.platform=='e4':
                subscribe(self,self.measured_path)
            else:
                self.measured_path.simulation = True
                subscribe_camera(self,self.measured_path,'/camera/camera_info')
        self.terminal_link=None
        if self.platform=='e4' and self.operator_input=='terminal' and not self.dry:
            from .terminal_permit import TerminalLink
            self.terminal_link=TerminalLink()
        if self.modular_stack and not self.dry:
            from .terminal_permit import OperatorLink
            self.terminal_link = OperatorLink()
        self.source_timing={}
        self.scan_audit={}
        self.cloud_processing_ms=None
        self.aux_stamp = -math.inf
        self.aux_reason = 'NO_AUX_OBSERVATION'
        self.near_box = None
        self.rejected_scans = []
        self.session_stamp=-math.inf
        self.alive_stamp=-math.inf
        self.separate=self.declare_parameter('independent_recorder',False).value
        self.start_window = LaneStartWindow() if self.platform == 'e4' and self.separate else None
        if self.platform=='e4':
            self.create_subscription(Header,'/sly/session/ready' if self.separate else '/sly/session/recording',self.on_session,5)
        if self.platform == 'e4' and self.separate:
            self.create_subscription(Header, '/sly/session/alive', self.on_alive, 5)
        self.frames = {}
        self.travel_history = deque(maxlen=250)
        if self.modular_stack:
            self.start_window = self.mission.start_window
            self.create_subscription(String, '/sly/auto/frame', self.on_auto_frame, 1)
        else:
            self.create_subscription(Path, '/sly/lane/local_path', self.on_path, 10)
            self.create_subscription(DiagnosticArray, '/sly/lane/status', self.on_lane_status, 10)
        scan_qos=(QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)
                  if self.platform=='sim' else qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/ouster/points' if self.platform=='e4' else '/scan/points', self.on_cloud, scan_qos)
        stop_topic = '/sly/objects/stop_observations' if self.platform == 'e4' else '/sly/objects/observations'
        self.create_subscription(DiagnosticArray, stop_topic, self.on_objects, 10)
        if self.platform == 'e4':
            self.create_subscription(DiagnosticArray, '/sly/objects/branch_status', self.on_aux_health, 5)
        self.get_logger().info(f'{self.platform} mission adapter, {self.profile}, {mode}')

    def on_aux_health(self, msg):
        for row in msg.status:
            if row.name=='road_users':
                self.aux_stamp = seconds(msg.header.stamp)
                self.aux_reason = row.message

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
            self.remember_path(lane)
            if self.start_window is not None and not self.mission.armed:
                self.start_window.observe(lane, self.now())
            self.frames = {s: r for s,r in self.frames.items() if s > stamp}
        elif len(self.frames) > 12:
            del self.frames[min(self.frames)]

    def remember_path(self, lane):
        if self.measured_path:
            if not lane.error() and lane.mode not in ('predicted_cached_path', 'field_turn_reference') and not self.mission.wait_lane_recovery:
                self.measured_path.observe(lane.stamp, lane.path, lane.epoch)
            elif self.mission.state == 'STOPPED':
                self.measured_path.reference = None

    def on_turn_paint(self, msg):
        from .turn_handback import Paint
        image, camera = msg.mask, msg.camera
        ts = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if (msg.reason != 'OK' or camera.header != msg.header or image.header != msg.header
                or not camera.header.frame_id or camera.k[0] <= 0 or camera.k[4] <= 0
                or not np.isfinite(camera.k).all() or min(image.height,image.width) == 0
                or image.encoding != 'mono8' or not 0 <= self.now()-ts*1e-9 <= .5
                or (camera.width,camera.height) != (image.width,image.height)
                or image.step < image.width or len(image.data) != image.height*image.step
                or ts in self.turn_masks):
            return
        mask = np.frombuffer(image.data,np.uint8).reshape(image.height,image.step)[:,:image.width]
        paint = Paint(self.turn_projector,dict(K=list(camera.k)),mask,msg.header.frame_id)
        self.turn_masks[ts] = paint
        while len(self.turn_masks)>16:
            del self.turn_masks[min(self.turn_masks)]
        if self.pending_fused_lane is not None and self.pending_fused_lane.stamp_ns == ts:
            lane, self.pending_fused_lane = self.pending_fused_lane, None
            self.apply_auto_lane(lane,self.now(),paint)
            return
        lane = self.mission.lane
        if lane is not None and lane.stamp_ns == ts:
            if self.mission.armed and self.mission.handoff and self.operator_free_for_handback() and lane.epoch==self.mission.recovery_epoch:
                self.mission.turn.record_reference(lane,paint)
            self.mission.late_turn_paint(lane,self.now(),paint,self.measured_path,self.operator_free_for_handback())

    def on_auto_frame(self, msg):
        from .gem07_mission import decode_auto_frame
        now = self.now()
        try:
            lane = decode_auto_frame(msg.data, self.gate.max_speed, self.gate.max_steering)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            self.pending_fused_lane = None
            self.mission.invalidate_input('INVALID_AUTO_FRAME')
            self.measured_path.reference = None
            self.get_logger().warning(f'Invalid automatic request: {exc}', throttle_duration_sec=2.)
            return
        if lane is None or not -.05 <= now-lane.stamp <= .5:
            return
        if self.mission.lane is not None and lane.stamp <= self.mission.lane.stamp:
            return
        if self.pending_fused_lane is not None and self.pending_fused_lane.stamp >= lane.stamp:
            return
        self.pending_fused_lane = None
        paint = self.turn_masks.get(lane.stamp_ns)
        if self.mission.turn and (lane.reference_stamp_ns or lane.outer_stamp_ns or self.mission.turn.outgoing is not None and not lane.error()) and paint is None:
            self.pending_fused_lane = lane
            return
        self.apply_auto_lane(lane,now,paint)

    def apply_auto_lane(self,lane,now,paint):
        if self.mission.lane is not None and lane.stamp <= self.mission.lane.stamp:
            return
        turn=self.mission.turn
        check_exit=bool(turn and turn.outgoing is not None and not lane.error())
        if (turn and paint and self.mission.armed and self.mission.handoff and self.operator_free_for_handback()
                and lane.epoch==self.mission.recovery_epoch):
            turn.record_reference(lane,paint)
        if lane.reference_stamp_ns or lane.outer_stamp_ns or check_exit:
            try:
                if self.mission.turn is None or paint is None:
                    raise ValueError('TURN_EVIDENCE_MISSING')
                if lane.reference_stamp_ns:
                    if (not self.mission.armed or not self.mission.handoff or self.mission.auto_reauth
                            or self.mission.identity_input_gap or not self.operator_free_for_handback()
                            or self.mission.recovery_epoch!=lane.epoch or self.mission.event_station is not None
                            or self.mission.range_wait or self.mission.range_misses or self.mission.zero_pending is not None
                            or self.mission.health(now)):
                        raise ValueError('TURN_REFERENCE_AUTHORITY')
                    turn.registered_reference(lane,paint,self.measured_path)
                elif lane.outer_stamp_ns:
                    turn.fused_turn(lane,paint,self.measured_path)
                    lane.turn_verified = True
                    turn.exit_observations=0
                    turn.outgoing=(lane.stamp_ns,lane.epoch,-1 if lane.mode=='single_left' else 1,np.asarray(lane.path))
                else:
                    turn.continue_exit(lane,paint,self.measured_path)
            except ValueError as exc:
                if str(exc) == 'TURN_CONTINUITY_EXPIRED' and self.mission.armed:
                    turn.clear()
                    self.mission.identity_input_gap = True
                    self.mission.begin_lane_wait('TURN_CONTINUITY_EXPIRED')
                lane.speed = lane.steer = 0.
                self.mission.identity_reason = str(exc)
                lane.metric = 'NO_RELIABLE_SINGLE_BOUNDARY'
                lane.current_paint = False
        self.remember_timing('lane', lane.stamp)
        self.mission.observe_lane(lane, now, motion=self.measured_path, operator_free=self.operator_free_for_handback(),
                                  paint=paint)
        self.remember_path(lane)
        if self.mission.armed and not self.mission.start_window.blocker(now):
            self.start_marker('PATH_READY', source_stamp_s=lane.stamp)

    def compatible_partial_frames(self, now):
        """Never cover a reported zero, identity change or geometric contradiction."""
        from .observed_corridor import agreement
        if self.measured_path.reference is None:
            return False
        source, path, epoch = self.measured_path.reference
        for stamp, fields in self.frames.items():
            if stamp*1e-9 <= source or now-stamp*1e-9 > .5:
                continue
            if 'cmd' in fields and fields['cmd'][0] <= 0:
                return False
            if 'status' in fields:
                _,metric,_,identity=fields['status']
                if metric!='MODEL_GROUND_PROJECTION' or identity!=epoch:
                    return False
            if 'path' in fields:
                points=np.asarray(fields['path'])
                if points.shape[0]<4 or not agreement(points,path,.25):
                    return False
        return True

    def on_alive(self, msg):
        stamp = seconds(msg.stamp)
        if msg.frame_id == 'GEM07' and -.05 <= self.now()-stamp <= .5:
            self.alive_stamp = stamp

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
        x,y,yaw=m.pose or (0.,0.,0.)
        dyaw = 0.
        if self.measured_path:
            from .e4_continuation import front_angle
            angle = self.measured_path.prior(self.measured_path.wheel,stamp)
            if angle is not None and self.measured_path.prior(self.measured_path.gear,stamp)==3 and m.pose and stamp-m.odom_stamp<=.1:
                try:
                    dyaw = self.speed*math.tan(front_angle(angle))/self.measured_path.wheelbase*(stamp-m.odom_stamp)
                except ValueError:
                    dyaw = 0.
            else:
                dyaw = 0.
        if m.pose and stamp-m.odom_stamp<=.5:
            distance=(stamp-m.odom_stamp)*(self.speed+m.speed)*.5
            x+=distance*math.cos(yaw+dyaw/2)
            y+=distance*math.sin(yaw+dyaw/2)
            yaw+=dyaw
        m.odom(stamp,x,y,yaw,self.speed)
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
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.mission.odom(stamp, position.x, position.y, yaw, v)
        if self.measured_path and self.measured_path.simulation:
            motion = self.measured_path
            if v < -.001 or not math.isfinite(v+w) or (abs(v)<.001 and abs(w)>.01):
                motion.samples.clear()
                motion.reference = None
            elif not motion.samples or stamp>motion.samples[-1][0]:
                delta=math.atan(motion.wheelbase*w/v) if v>=.001 else 0.
                motion.samples.append((stamp,max(0.,v),delta,None))
        if not self.travel_history or stamp > self.travel_history[-1][0]:
            self.travel_history.append((stamp, self.mission.travel))

    def on_cloud(self, msg):
        self.remember_timing('scan',seconds(msg.header.stamp))
        start=time.monotonic()
        self.scan_audit.clear()
        missing_path=False
        path_stamp=None
        try:
            if self.mission.lidar_mode == 'stop-range' and self.modular_stack:
                from .stop_range import _MOUNTS
                stamp = seconds(msg.header.stamp)
                if msg.header.frame_id.lstrip('/') == _MOUNTS['e4'][0] and msg.width and msg.height and len(msg.data):
                    if -.05 <= self.now()-stamp <= .5:
                        self.mission.scan_stamp = max(stamp, self.mission.scan_stamp)
                return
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
        if self.modular_stack and not self.mission.stop_sign:
            self.mission.objects(stamp, (), None)
            return
        signs = []
        near_sign_unranged = False
        near_boxes = []
        ranged_boxes = []
        for obj in msg.status:
            fields = {kv.key:kv.value for kv in obj.values}
            if obj.name != 'stop sign':
                continue
            try:
                if fields.get('valid','').lower() != 'true':
                    # Apparent size is a warning, never a substitute for metric range.
                    if (float(fields.get('box_height_fraction', 0)) >= .08
                            and float(fields.get('face_red_fraction') or 0) >= .16):
                        box=json.loads(fields['xyxy'])
                        if (isinstance(box,list) and len(box)==4 and all(isinstance(x,(int,float)) and math.isfinite(x) for x in box)
                                and box[2]>box[0] and box[3]>box[1]):
                            near_boxes.append(box)
                    continue
                signs.append((float(fields['forward_m']), float(fields['lateral_m']),
                              int(fields['range_scan_stamp_ns'])*1e-9))
                if fields.get('xyxy'):
                    ranged_boxes.append((json.loads(fields['xyxy']), signs[-1]))
            except (KeyError, ValueError):
                continue
        from .m4_mission import box_overlap, confirmed_other_side
        if near_boxes:
            near_sign_unranged = True
            matches = [box for box in near_boxes if self.near_box and box_overlap(self.near_box,box)]
            if len(matches)==1:
                self.near_box = matches[0]
            elif not self.mission.range_wait:
                # A different apparent face starts a new track. Multiple boxes
                # overlapping an existing track do not count as corroboration.
                self.near_box = max(near_boxes,key=lambda b:(b[2]-b[0])*(b[3]-b[1]))
                self.mission.range_misses = 0
            self.rejected_scans.clear()
        elif self.mission.range_wait:
            lane = self.mission.lane
            outside = [sample for box,sample in ranged_boxes if self.near_box and box_overlap(self.near_box,box)
                       and lane and not lane.error() and lane.mode not in ('predicted_cached_path','field_turn_reference')
                       and abs(lane.stamp-stamp)<=.15 and abs(sample[2]-stamp)<=.15
                       and confirmed_other_side(lane.path, sample[0]+self.mission.rear, sample[1])]
            if len(outside)==1 and abs(self.speed)<.05:
                scan = outside[0][2]
                if self.rejected_scans and scan-self.rejected_scans[-1]>.5:
                    self.rejected_scans.clear()
                if not self.rejected_scans or scan>self.rejected_scans[-1]:
                    self.rejected_scans.append(scan)
                if len(self.rejected_scans)>=3 and self.mission.event_station is None:
                    self.mission.range_wait = False
                    self.rejected_scans.clear()
                    self.near_box = None
            else:
                self.rejected_scans.clear()
        travel = None
        if self.travel_history:
            measurements = list(self.travel_history)
            if measurements[0][0]-.05 <= stamp <= measurements[-1][0]+.05:
                t,s = zip(*measurements)
                travel = float(np.interp(stamp,t,s))
        self.mission.objects(stamp, signs, travel, near_sign_unranged=near_sign_unranged)

    def permission_held(self):
        if self.operator_input in ('terminal','operator'):
            return bool(self.terminal_link and self.terminal_link.connected())
        return super().permission_held()

    def arm_from_terminal(self):
        from std_srvs.srv import SetBool
        res=self.handle_enable(True,SetBool.Response(),local_start=True)
        return res.success,res.message

    def on_enable(self, req, res):
        return self.handle_enable(req.data,res)

    def handle_enable(self, enable, res, *, local_start=False):
        if self.modular_stack:
            return self.operator_enable(enable,res,local_start=local_start)
        if not enable:
            if self.mission.state!='STOPPED':
                self.mission.stop('OPERATOR_STOP')
            res.success, res.message = True, self.mission.reason
        elif self.operator_input=='terminal' and not local_start:
            res.success,res.message=False,'USE_LOCAL_TERMINAL_ENABLE'
        elif self.start_window is not None and self.mission.state == 'STOPPED':
            res.success,res.message=False,'RESTART_TRIAL_REQUIRED'
        elif local_start and (self.mission.lane is None or self.mission.lane.error()):
            res.success,res.message=False,'WAIT_FOR_CURRENT_LANE'
        elif self.dry or self.competing():
            res.success, res.message = False, 'OBSERVE_ONLY_OR_COMPETING'
        elif self.platform=='e4' and (self.ever_armed or self.enabled_report or self.gear!=2):
            res.success,res.message=False,'REQUIRE_DISABLED_NEUTRAL'
        else:
            fault=self.physical_fault() if self.platform=='e4' else ''
            if not fault and self.start_window is not None:
                fault = self.mission.health(self.now()) or self.start_window.blocker(self.now())
            if fault:
                res.success,res.message=False,fault
            else:
                res.success, res.message = self.mission.arm(self.now())
                if res.success and self.platform=='e4':
                    self.ever_armed=self.gate.enabled=True
                    self.set_e4_state('ENABLING')
        return res

    def operator_enable(self, enable, response, *, local_start):
        m = self.mission
        if not enable:
            m.stop('OPERATOR_STOP')
            if self.terminal_link:
                self.terminal_link.drop()
            response.success, response.message = True, m.reason
            return response
        if local_start:
            self.begin_start_attempt()
        fault = self.physical_fault()
        if not local_start:
            fault = 'USE_LOCAL_OPERATOR'
        elif self.dry:
            fault = 'OBSERVE_ONLY'
        elif not fault and (self.ever_armed or self.enabled_report or self.gear != 2):
            fault = 'REQUIRE_DISABLED_NEUTRAL'
        if fault:
            response.success, response.message = False, fault
        else:
            response.success, response.message = m.arm(self.now())
        if local_start:
            self.start_marker('PERMIT_GRANTED' if response.success else 'PERMIT_REFUSED', reason=response.message)
            if response.success and not m.start_window.blocker(self.now()):
                self.start_marker('PATH_READY', source_stamp_s=m.lane.stamp)
        return response

    def operator_free_for_handback(self):
        link = self.terminal_link
        return bool(link and link.connected() and not link.braked and not link.keys)

    def resume_operator(self):
        fault = self.physical_fault()
        if fault:
            return False, fault
        if not self.terminal_link.braked and not self.mission.auto_reauth:
            return True, 'ALREADY_ENABLED'
        if not self.mission.resume(self.now()):
            return False, 'REQUIRE_FRESH_STATIONARY_FEEDBACK'
        self.begin_start_attempt()
        self.start_marker('PERMIT_GRANTED', reason='BRAKE_OR_RECOVERY_RELEASE')
        if self.mission.lane and not self.mission.start_window.blocker(self.now()):
            self.start_marker('PATH_READY', source_stamp_s=self.mission.lane.stamp)
        self.selection.handback = True
        return True, 'OPERATOR_RESUMED'

    def physical_fault(self):
        flags=self.flags()
        if flags['override']:
            return 'MANUAL_OVERRIDE'
        if flags['competing']:
            return 'COMPETING_PUBLISHER'
        unarmed_operator = (self.modular_stack and not self.mission.armed
                            and self.hardware_fault == 'OPERATOR_LOST')
        if self.hardware_fault and not unarmed_operator:
            return self.hardware_fault
        if not 0<=self.age_clock()-self.feedback_time<=.5:
            return 'STALE_VEHICLE_SPEED'
        if self.modular_stack:
            if not -.05 <= self.now()-self.alive_stamp <= .5:
                return 'SESSION_HEARTBEAT_LOST'
            return ''
        if self.separate and self.mission.armed:
            if not -.05 <= self.now()-self.alive_stamp <= .5:
                return 'SESSION_HEARTBEAT_LOST'
            return ''
        if not -.05<=self.now()-self.session_stamp<=.5:
            return 'SESSION_INPUTS_UNAVAILABLE' if self.separate else 'SESSION_RECORDING_UNAVAILABLE'
        return ''

    def tick(self):
        m = self.mission
        if self.terminal_link:
            withdrawn=(self.terminal_link.poll(self.arm_from_terminal, self.resume_operator) if self.modular_stack
                       else self.terminal_link.poll(self.arm_from_terminal))
            if withdrawn and m.armed:
                if self.modular_stack:
                    self.start_marker('PERMIT_WITHDRAWN', reason=withdrawn)
                m.stop(withdrawn)
        competing = self.competing()
        fault=self.physical_fault() if self.platform=='e4' else ('COMPETING_PUBLISHER' if competing else '')
        if fault and m.armed:
            if self.modular_stack:
                self.start_marker('HARDWARE_OR_SESSION_FAULT', reason=fault)
            m.stop(fault)
        if self.platform=='e4' and competing:
            self.ever_armed=False
            self.e4_state='RELEASED'
        m.terminal_limit=self.terminal_limit
        was_armed = m.armed
        now = self.now()
        if self.modular_stack and m.confirm_identity(now, self.operator_free_for_handback() and not fault and not competing):
            self.get_logger().info(f'Lane identity reconfirmed from measured paint: {m.recovery_epoch}')
        speed, steering = m.tick(now)
        if self.modular_stack and m.reason == 'LANE_IDENTITY_RECONFIRM_REQUIRED' and m.identity_reason:
            m.reason = m.identity_reason
        if self.measured_path and m.armed and m.state=='WAIT_LANE_RECOVERY':
            can_continue = (m.handoff and not m.range_wait and m.event_station is None
                            and m.range_misses == 0
                            and m.reason in ('STALE_LANE','WAIT_CURRENT_OBSERVATION')
                            and m.zero_pending is None and self.compatible_partial_frames(self.now())
                            and (m.lidar_mode=='stop-range' or (not m.scan_without_path and m.clearance is not None))
                            and m.health(self.now()) in ('','STALE_LANE'))
            from .finite_path import FinitePathCache
            from .m4_mission import LANE_INPUT_DELAYS
            can_continue = can_continue and m.lane is not None and (
                (m.reason == 'STALE_LANE' and not m.lane.error()) or
                m.lane.error() in (FinitePathCache.SUPPORT_FAILURES | LANE_INPUT_DELAYS))
            if can_continue:
                try:
                    cached = self.measured_path.predict(self.now(), active=True)
                    speed = min(m.cache_speed_limit(self.now()),m.max_speed,m.terminal_limit,cached['speed'])
                    steering = cached['steering_angle']
                    self.last_preview = dict(cache_age_s=cached['cache_age_s'], cache_distance_m=cached['cache_travel_m'])
                    m.state, m.out_speed, m.out_steer = 'CACHED_PATH', speed, steering
                except ValueError as error:
                    self.last_preview = dict(cache_reason=str(error))
        if self.modular_stack:
            link = self.terminal_link
            traffic_blocked = bool(m.manual_blocker(self.now())) or m.state in ('STOP_HOLD','WAIT_STOP_RANGE')
            speed, steering = self.selection.select(self.now(), m, (speed,steering), link.keys if link else (),
                                                    bool(link and link.braked), traffic_blocked=traffic_blocked)
            if m.armed and speed > 0:
                self.start_marker('POSITIVE_REQUEST', speed_mps=speed)
                if not self.ever_armed:
                    # E permits waiting; start the physical sequence only when a
                    # source actually supplies motion, rechecking neutral at that instant.
                    if self.enabled_report or self.gear != 2 or abs(self.speed) >= .05:
                        m.stop('REQUIRE_DISABLED_STATIONARY_NEUTRAL')
                        speed = steering = 0.
                    else:
                        self.ever_armed = self.gate.enabled = True
                        self.set_e4_state('ENABLING')
            if not m.armed and link and link.connected():
                link.drop()
        if was_armed and m.reauth_required and self.terminal_link:
            self.terminal_link.drop()
            if self.start_window:
                self.start_window = LaneStartWindow()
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
            values['road_users_health'] = self.aux_reason if -.05 <= self.now()-self.aux_stamp <= .5 else 'STALE_AUX_DETECTION'
            values.update(e4_state=self.e4_state,operator_permission=self.permission_held(),
                          operator_input=self.operator_input,keyboard_session=self.keyboard_session,
                          hardware_fault=fault)
            values['inputs_fresh' if self.separate else 'recording_fresh']=self.now()-self.session_stamp<=.5
            if self.separate and not self.modular_stack and not m.armed:
                # Display blockers in the order an operator can address them before
                # opening the permit terminal. The physical permit check still runs on enable.
                readiness_fault='' if fault=='TERMINAL_LOST' and not self.ever_armed else fault
                values['readiness_reason']=(
                    readiness_fault or ('SESSION_INPUTS_UNAVAILABLE' if not values['inputs_fresh'] else '')
                    or (m.lane.error() if m.lane else 'WAIT_FOR_CURRENT_LANE') or m.health(self.now())
                    or ('STOP_RANGE_REQUIRED' if m.range_wait else '')
                    or ('REQUIRE_DISABLED_NEUTRAL' if self.enabled_report or self.gear!=2 else '')
                    or ('VEHICLE_MOVING' if abs(m.speed)>=.05 else '')
                    or ('RESTART_TRIAL_REQUIRED' if m.state == 'STOPPED' else '')
                    or self.start_window.blocker(self.now())
                    or ('OBSERVE_ONLY' if self.dry else 'AWAIT_OPERATOR'))
        if self.modular_stack:
            now = self.now()
            values.update(command_source=self.selection.source, stop_sign=m.stop_sign, permit_latched=m.armed,
                          brake_latched=bool(link and link.braked), auto_reauth_required=m.auto_reauth,
                          range_available=m.range_available(now), scan_stamp_s=m.scan_stamp,
                          stop_observation_stamp_s=m.objects_stamp,
                          auto_stamp_s=m.lane.stamp if m.lane else None,
                          session_alive=-.05 <= now-self.alive_stamp <= .5)
            if not m.armed:
                readiness_fault = '' if fault == 'OPERATOR_LOST' and not self.ever_armed else fault
                values['readiness_reason'] = (readiness_fault or ('REQUIRE_DISABLED_NEUTRAL' if self.ever_armed or self.enabled_report or self.gear != 2 else '')
                                              or ('VEHICLE_MOVING' if abs(self.speed) >= .05 else '')
                                              or ('OBSERVE_ONLY' if self.dry else 'AWAIT_OPERATOR'))
            values['auto_readiness'] = m.start_window.blocker(now) or 'PATH_READY'
            values['manual_blocker'] = m.manual_blocker(now) or 'NONE'
        if m.recover_lane:
            now = self.now()
            if m.state in ('WAIT_LANE_RECOVERY','CACHED_PATH'):
                values.update(self.last_preview)
            values.update(first_degradation=m.recovery_reason if m.wait_lane_recovery else None,
                          path_source=m.lane.mode if m.lane else 'none',
                          observation_age_s=(now-m.last_measured_lane if m.last_measured_lane is not None else None),
                          recovery_age_s=(now-m.recovery_started if m.recovery_started is not None else None),
                          session_alive=(-.05 <= now-self.alive_stamp <= .5) if self.separate else None)
            if m.state=='CACHED_PATH':
                values['path_source']='predicted_cached_path'
            if self.frames:
                values['lane_missing'] = sorted({'cmd','status','path'} - self.frames[max(self.frames)].keys())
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
