"""ROS adapter: stamped visual evidence and optional model-based metric paths."""

from collections import OrderedDict
import json
from pathlib import Path as FilePath

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from .footprint import footprint_observation
from .core import LaneDetector
from .control import ImageServo
from .geometry import VisualPurePursuit, load_control_config
from geometry_msgs.msg import PoseStamped
from ackermann_msgs.msg import AckermannDriveStamped
from std_srvs.srv import Trigger


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def camera_dict(info):
    return dict(width=info.width, height=info.height, K=list(info.k), D=list(info.d),
                distortion_model=info.distortion_model)


class LaneNode(Node):
    node_name = "sly_lane_perception"
    default_config = "real_bag.yaml"
    default_control = ""
    path_only = False
    load_mask = True

    def __init__(self):
        super().__init__(self.node_name)
        default = FilePath(get_package_share_directory("sly_lane_following")) / "config" / self.default_config
        self.declare_parameter("config", str(default))
        self.declare_parameter("image_topic", "/oak/rgb/image_raw")
        self.declare_parameter("camera_info_topic", "/oak/rgb/camera_info")
        self.declare_parameter("reliable_input", True)
        self.declare_parameter("input_timeout_s", 0.5)
        self.timeout = float(self.get_parameter("input_timeout_s").value)
        if self.timeout <= 0:
            raise ValueError("input_timeout_s must be positive")
        with open(self.get_parameter("config").value, encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream)
        if not isinstance(self.config, dict):
            raise ValueError("Lane config must be a YAML mapping")
        self.detector = LaneDetector(self.config, load_mask=self.load_mask)
        self.declare_parameter("control_config", str(default.parent/self.default_control) if self.default_control else "")
        control_file = self.get_parameter("control_config").value
        control_cfg = load_control_config(control_file) if control_file else {}
        if control_cfg.get("controller", "image_servo") not in ("pure_pursuit", "image_servo"):
            raise ValueError("Unknown controller")
        self.metric_control = control_cfg.get("controller") == "pure_pursuit"
        self.servo = (VisualPurePursuit(control_cfg) if self.metric_control else ImageServo(control_cfg)) if control_file else None
        self.declare_parameter("footprint_diagnostics", False)
        self.shadow = None
        if self.declare_parameter('e4_motion_preview', False).value:
            from .e4_continuation import MeasuredPath, subscribe
            self.shadow = MeasuredPath(control_cfg)
            subscribe(self,self.shadow)
            self.preview_pub = self.create_publisher(DiagnosticArray, '/sly/lane/cache_preview', 5)
        self.last_footprint = None
        self.footprint_pub = None
        if self.get_parameter("footprint_diagnostics").value:
            if control_cfg.get("geometry_source") != "official_e4_and_depthai_nominal_no_eeprom":
                raise ValueError("FOOTPRINT_DIAGNOSTICS_REQUIRES_E4_GEOMETRY")
            self.footprint_pub = self.create_publisher(DiagnosticArray, "/sly/lane/footprint_status", 5)
        self.path_memory=None
        if control_cfg.get('runtime_path_cache',False):
            if not self.get_parameter('use_sim_time').value or control_cfg.get('geometry_source')!='official_simulator_wheel_contact_plane':
                raise ValueError('RUNTIME_CACHE_REQUIRES_HIGHBAY_SIMULATION')
            if not self.metric_control or self.servo.corridor is None:
                raise ValueError('RUNTIME_CACHE_REQUIRES_METRIC_CORRIDOR')
            from .runtime_cache import RuntimePathCache
            self.path_memory=RuntimePathCache(self.servo.corridor,control_cfg)
            self.servo.corridor=self.path_memory
        self.adaptive_speed=bool(control_cfg.get('adaptive_speed',False))
        self.speed_feedback=None
        if self.adaptive_speed or self.path_memory:
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry,'/odom',self.on_speed_feedback,10)
        self.perception_only = self.declare_parameter("perception_only", False).value
        self.request_pub = self.create_publisher(AckermannDriveStamped, "/sly/control/request", 5) if self.servo and not self.perception_only and not self.path_only else None
        self.create_service(Trigger, self.reset_topic, self.reset_service)
        self.declare_parameter("trace_path", "")
        trace_path=self.get_parameter("trace_path").value
        self.trace=open(trace_path,"x",buffering=1) if trace_path else None
        self.bridge = CvBridge()
        self.images, self.infos = OrderedDict(), OrderedDict()
        self.last_clock = self.get_clock().now().nanoseconds
        self.last_received = self.last_clock
        self.waiting_for_info = None
        self.last_processed = None
        self.last_source = None
        self.last_decoded = None
        self.last_header = None
        self.last_reason = None
        self.timeout_sent = False
        reliability = ReliabilityPolicy.RELIABLE if self.get_parameter("reliable_input").value else ReliabilityPolicy.BEST_EFFORT
        # The live e4 stack can process an exact RGB/CameraInfo pair immediately.
        # The existing timer still checks missing partners and input freshness.
        on_pair = self.declare_parameter("process_on_pair", False).value
        self.pair_wakeup = self.create_guard_condition(self.tick) if on_pair else None
        qos = QoSProfile(depth=2 if on_pair else 5, reliability=reliability, durability=DurabilityPolicy.VOLATILE)
        self.configure_io(qos)
        self.create_timer(1.0 / 30.0, self.tick)

    reset_topic = "/sly/lane/reset"

    def configure_io(self, qos):
        self.configure_outputs()
        self.subscribe_camera(qos)

    def configure_outputs(self):
        self.debug_pub = self.create_publisher(Image, "/sly/lane/debug_image", 2)
        self.status_pub = self.create_publisher(DiagnosticArray, "/sly/lane/status", 5)
        self.path_pub = self.create_publisher(Path, "/sly/lane/local_path", 5)

    def subscribe_camera(self, qos):
        self.create_subscription(Image, self.get_parameter("image_topic").value, self.on_image, qos)
        self.create_subscription(CameraInfo, self.get_parameter("camera_info_topic").value, self.on_info, qos)

    def on_speed_feedback(self,msg):
        self.speed_feedback=(msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,float(msg.twist.twist.linear.x))
        if self.path_memory:
            self.path_memory.feedback_sample(self.speed_feedback[0],self.speed_feedback[1],float(msg.twist.twist.angular.z))

    def reset_service(self, request, response):
        self.reset()
        response.success=True
        response.message="Perception reset only; actuator enable remains separate."
        return response

    def reset(self):
        self.detector = LaneDetector(self.config, load_mask=self.load_mask)
        if self.servo: self.servo.reset()
        self.images.clear()
        self.infos.clear()
        self.waiting_for_info = None
        self.last_processed = self.last_source = None
        self.last_decoded = self.last_header = None
        self.last_footprint = None
        self.timeout_sent = False

    def check_clock(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_clock:
            self.reset()
            self.last_received = now
        self.last_clock = now
        return now

    @staticmethod
    def cache(target, message):
        target[stamp_ns(message.header)] = message
        while len(target) > 20:
            target.popitem(last=False)

    def on_image(self, msg):
        now = self.check_clock()
        stamp = stamp_ns(msg.header)
        if self.last_source is not None and stamp < self.last_source - 1_000_000_000:
            self.reset()
        if now - self.last_received > self.timeout * 1e9:
            self.waiting_for_info = None
        self.last_source = stamp
        self.last_received = now
        self.timeout_sent = False
        self.cache(self.images, msg)
        if self.pair_wakeup and stamp in self.infos:
            self.pair_wakeup.trigger()

    def on_info(self, msg):
        self.check_clock()
        self.cache(self.infos, msg)
        if self.pair_wakeup and stamp_ns(msg.header) in self.images:
            self.pair_wakeup.trigger()

    def tick(self):
        now = self.check_clock()
        # ROS time freezes while bag playback is paused, so pausing is not a timeout.
        if (now - self.last_received) / 1e9 > self.timeout:
            if not self.timeout_sent:
                self.failure("STALE_IMAGE", self.last_header, self.last_decoded)
                self.timeout_sent = True
            return
        newer = [t for t in self.images if self.last_processed is None or t > self.last_processed]
        if not newer:
            return
        paired = [t for t in newer if t in self.infos]
        if not paired:
            # Report the image that actually waited, even if a newer one just arrived.
            if self.waiting_for_info is None:
                self.waiting_for_info = now, self.images[max(newer)].header
            else:
                since, header = self.waiting_for_info
                if now - since > 200_000_000:
                    self.failure("CAMERA_INFO_MISSING", header)
                    self.waiting_for_info = now, self.images[max(newer)].header
            return
        stamp = max(paired)
        image = self.images[stamp]
        info = self.infos[stamp]
        self.waiting_for_info = None
        self.last_processed = stamp
        if (now - stamp) / 1e9 > self.timeout:
            self.failure("STALE_IMAGE_HEADER", image.header)
            return
        if image.header.frame_id != info.header.frame_id:
            self.failure("CAMERA_INFO_FRAME_MISMATCH", image.header)
            return
        try:
            raw = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
            self.last_decoded, self.last_header = raw, image.header
            self.process_camera_frame(raw, info, stamp, image.header)
        except (ValueError, TypeError, CvBridgeError, cv2.error) as exc:
            self.failure("PROCESSING_ERROR", image.header, detail=str(exc))

    def process_camera_frame(self, raw, info, stamp, header, observed_mask=None):
        camera = camera_dict(info)
        if (self.metric_control and self.servo.cfg.get('observed_lane_handoff')
                and (self.detector.identity_lost or self.servo.corridor.lost_both(stamp,self.detector.cfg['memory_s']))):
            # Start a fresh geometric acquisition. Never transfer single-side roles
            # or measured width to a new corridor after losing both identities.
            self.detector.begin_ego_reacquisition()
            self.servo.corridor.start_reacquisition()
        previous_gray, previous_stamp = self.detector.gray_previous,self.detector.last_stamp
        result = self.detector.process(raw, camera, stamp, observed_mask=observed_mask)
        if self.metric_control and self.servo.cfg.get('observed_lane_handoff'):
            current_gray = self.detector.gray_previous
            from .physical_identity import connect_observed, estimate_motion
            motions = {}
            def align_previous(points, source_stamp):
                anchor = getattr(self,'last_path_image',None)
                image = previous_gray if source_stamp==previous_stamp else (
                    anchor[1] if anchor and anchor[0]==source_stamp else None)
                if image is None or current_gray is None or not 0 < stamp-source_stamp <= 250_000_000:
                    return None
                if source_stamp not in motions:
                    motions[source_stamp] = estimate_motion(image,current_gray,self.servo.projector,camera,
                                                            (stamp-source_stamp)/1e9)
                motion=motions[source_stamp]
                if motion['valid']:
                    return points @ np.asarray(motion['rotation']) + motion['translation']
                return None
            result['_align_previous'] = lambda points,source: (align_previous(points,source) if source==previous_stamp else None)
            result['_align_confirmed'] = align_previous
            result['_paint_groups'] = lambda roles: connect_observed(current_gray,result['candidates'],roles)
            result['_retired_roles'] = self.detector.retired_roles
        if observed_mask is not None and self.metric_control and self.servo.cfg.get("field_island_turn"):
            result["_field_mask"] = observed_mask
            motion = getattr(self, 'island_motion', None)
            if motion is not None:
                from .island_handoff import align_paint
                result['_field_motion'] = lambda path, source: align_paint(motion, path, source, stamp, self.servo.cfg['field_width_m'])
        debug = result.get("debug_image")
        if debug is None:
            raise ValueError("LaneDetector.process must return debug_image")
        if self.servo:
            if self.adaptive_speed:
                from .speed_profile import single_speed_bound
                self.servo.cfg['single_speed_bound']=single_speed_bound(self.speed_feedback,self.servo.last_stamp,stamp)
            control = self.servo.compute(result,raw.shape,stamp,camera,path_only=self.path_only) if self.metric_control else self.servo.compute(result,raw.shape,stamp)
            if result.pop('_align_previous',None) and control.get('valid') and control.get('observation_mode') not in ('predicted_cached_path', 'field_turn_reference'):
                self.last_path_image=(stamp,current_gray)
            result.pop('_field_mask',None)
            result.pop('_field_motion', None)
            result.pop('_align_confirmed',None)
            result.pop('_paint_groups',None)
            result.pop('_retired_roles',None)
            field = getattr(self.servo.corridor, 'field_diagnostic', {})
            if field:
                if control.get('valid') and control.get('field_exit_pair'):
                    self.detector.remember_field_exit(control['field_exit_pair'], result['candidates'], stamp)
                control['field_perimeter'] = field.copy()
                if debug is not None:
                    perimeter = next((b for b in result['candidates'] if b['id'] == field.get('id')), None)
                    if perimeter is not None:
                        cv2.polylines(debug, [np.rint(perimeter['points']).astype(np.int32)], False, (255, 130, 200), 1)
                    caption = f"Outer {field['state']} {field['adjacency']} / {control.get('reason', '')}"
                    cv2.putText(debug, caption, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 230, 200), 1)
            if self.detector.reacquiring_ego:
                if control.get('valid') and control.get('selection') != 'observed_island_turn':
                    self.detector.reacquiring_ego=False
                elif result.get('vision_valid') and control['reason'] in ('NEW_PAIR_OUTSIDE_HEADING','CURRENT_NEAR_CORRIDOR_CONFLICT'):
                    self.detector.roles.clear()
                    self.detector.previous_pair=self.detector.pending_pair=None
                    self.detector.pending_count=0
            if control.get('observation_mode')=='predicted_cached_path' and control.get('valid'):
                control['speed']=min(control['speed'],.1)
                control['reason']='PURE_PURSUIT_CACHED_PATH'
            if self.shadow:
                from .finite_path import FinitePathCache
                data = {}
                if control.get('valid') and control.get('observation_mode') != 'predicted_cached_path':
                    self.shadow.observe(stamp*1e-9, control['metric_path'], getattr(self.servo.corridor,'epoch',0))
                    why = 'MEASURED_PATH'
                elif control.get('reason') in FinitePathCache.SUPPORT_FAILURES:
                    try:
                        preview = self.shadow.predict(stamp*1e-9)
                        data = {k:preview[k] for k in ('metric_path','target_rear_m','cache_age_s','cache_travel_m','steering_angle','motion_bound_verified')}
                        data['original_metric_path'] = self.shadow.reference[1].tolist()
                        data['rear_axle_motion_xy_yaw'] = preview['cache_pose']
                        if self.shadow.imu_observation:
                            data['imu_stamp_frame_yaw_rate'] = self.shadow.imu_observation
                        why = 'OBSERVATION_ONLY'
                    except ValueError as error:
                        why = str(error)
                else:
                    self.shadow.reference = None
                    why = control.get('reason','CONFLICT')
                row = DiagnosticStatus(name='sly/lane/cache_preview',message=why)
                row.values = [KeyValue(key=k,value=json.dumps(v)) for k,v in data.items()]
                self.preview_pub.publish(DiagnosticArray(header=header,status=[row]))
            result.update({k:control[k] for k in ("metric_valid","metric_reason","metric_path") if k in control})
            if self.metric_control:
                cv2.rectangle(debug,(0,29),(debug.shape[1],57),(0,0,0),-1)
                cv2.putText(debug, "GROUND MODEL | "+control["metric_reason"],(10,47),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
                if control.get("valid"):
                    if control.get('metric_path'):
                        projected=self.servo.projector.image(control['metric_path'],camera)
                        cv2.polylines(debug,[np.rint(projected).astype(np.int32)],False,(255,0,255),2)
                    mode=control.get('observation_mode','dual')
                    cv2.putText(debug,mode,(10,90),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
                    if mode.startswith(('single','mixed')):
                        cv2.rectangle(debug,(0,0),(debug.shape[1],28),(25,25,25),-1)
                        cv2.putText(debug,mode.upper()+' | CURRENT PAINT + ESTIMATED WIDTH',(10,21),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,255,255),1)
                    if "target_pixel" in control:
                        cv2.circle(debug,tuple(int(v) for v in control["target_pixel"]),7,(255,0,255),2)
                        cv2.putText(debug,f"Target {control['lookahead_actual_m']:.2f} m | curvature {control['curvature_request']:.3f}",(10,70),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
            result['control']=control
            for key,color in [('near',(255,0,255)),('far',(255,0,255)),('reference_near',(255,255,255)),('reference_far',(255,255,255))]:
                if key in control: cv2.circle(debug,tuple(int(v) for v in control[key]),5,color,2)
            if not self.path_only:
                cv2.putText(debug,f"{control['reason']} v={control['speed']:.2f} steer={control['steering_angle']:.3f}",
                        (10,debug.shape[0]-15),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
        if self.footprint_pub:
            try:
                roles = getattr(self.servo.corridor, 'ids', {})
                self.last_footprint = footprint_observation(result, self.servo.projector, camera, roles)
            except (ValueError, TypeError, IndexError, KeyError, FloatingPointError, np.linalg.LinAlgError) as exc:
                self.last_footprint = {"front_status": "UNKNOWN", "preview_status": "UNKNOWN",
                                       "detail": str(exc)}
        if self.trace:
            self.trace.write(json.dumps({k:v for k,v in result.items() if k != "debug_image"})+"\n")
        self.publish(result, header, debug)

    def failure(self, reason, header=None, image=None, detail=""):
        from .m4_mission import LANE_INPUT_DELAYS
        # A delayed or missing pair cannot refresh geometry. Preserve the last
        # measured identity; actual calibration and clock failures still reset it.
        if reason not in LANE_INPUT_DELAYS:
            self.detector = LaneDetector(self.config, load_mask=self.load_mask)
            if self.servo:self.servo.reset()
        header = header if header is not None else Header(stamp=self.get_clock().now().to_msg())
        result = {"vision_valid": False, "reason": reason, "confidence": 0.0, "selected": [], "detail": detail}
        debug = None
        if image is not None:
            debug = image.copy()
            cv2.putText(debug, reason, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255), 2)
        self.last_footprint = {"front_status": "UNKNOWN", "preview_status": "UNKNOWN", "detail": reason}
        self.publish(result, header, debug)

    def publish(self, result, header, debug=None):
        if debug is not None:
            msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            msg.header = header
            self.debug_pub.publish(msg)
        control = result.get('control',dict(speed=0.,steering_angle=0.,reason=result.get('reason','INVALID')))
        if self.request_pub:
            request=AckermannDriveStamped()
            request.header=header
            request.drive.speed=float(control['speed'])
            request.drive.steering_angle=float(control['steering_angle'])
            self.request_pub.publish(request)
        reason = str(result.get("reason", "UNKNOWN"))
        vision = DiagnosticStatus(
            name="sly/lane/vision", hardware_id=header.frame_id,
            level=DiagnosticStatus.OK if result.get("vision_valid", False) else DiagnosticStatus.WARN,
            message=reason,
            values=[KeyValue(key="vision_valid", value=str(bool(result.get("vision_valid", False))).lower()),
                    KeyValue(key="confidence", value=str(result.get("confidence", 0.0))),
                    KeyValue(key="selected", value=str(result.get("selected", []))),
                    KeyValue(key="coordinates", value="undistorted image pixels"),
                    KeyValue(key="corridor_epoch",value=str(getattr(getattr(self.servo,"corridor",None),"epoch",0))),
                    KeyValue(key="observation_mode",value=control.get("observation_mode","invalid")),
                    KeyValue(key="detail", value=str(result.get("detail", ""))),
                    KeyValue(key="control", value=str(control))],
        )
        metric = DiagnosticStatus(
            name="sly/lane/metric_path", hardware_id="sly_rear_axle_ground",
            level=DiagnosticStatus.OK if result.get("metric_valid") or not self.metric_control else DiagnosticStatus.WARN,
            message=result.get("metric_reason", "INVALID" if self.metric_control else "NOT_USED_IMAGE_SERVO"),
            values=[KeyValue(key="metric_valid", value=str(bool(result.get("metric_valid"))).lower()),
                    KeyValue(key="geometry_source",value=control.get("geometry_source","unused"))],
        )
        self.status_pub.publish(DiagnosticArray(header=header, status=[vision, metric]))
        empty = Path()
        empty.header.stamp = header.stamp
        empty.header.frame_id = "sly_rear_axle_ground"
        if result.get("metric_valid"):
            for x,y in result["metric_path"]:
                point=PoseStamped();point.header=empty.header
                point.pose.position.x=float(x);point.pose.position.y=float(y);point.pose.orientation.w=1.
                empty.poses.append(point)
        self.path_pub.publish(empty)
        if self.footprint_pub and self.last_footprint is not None:
            footprint = DiagnosticStatus(name="sly/lane/nominal_body", hardware_id=header.frame_id,
                                         message=self.last_footprint["front_status"],
                                         level=DiagnosticStatus.OK if self.last_footprint["front_status"] == "INSIDE" else DiagnosticStatus.WARN,
                                         values=[KeyValue(key="observation", value=json.dumps(self.last_footprint, allow_nan=False))])
            self.footprint_pub.publish(DiagnosticArray(header=header, status=[footprint]))
        if reason != self.last_reason:
            self.get_logger().info("Vision status: " + reason)
            self.last_reason = reason


def main(args=None, *, node_type=LaneNode):
    rclpy.init(args=args)
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
