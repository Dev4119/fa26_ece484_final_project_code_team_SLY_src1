"""Read-only RGB detector with time-matched LiDAR ranging for STOP signs."""
import json
import threading
import time
from collections import deque

import cv2
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from .stop_range import project_cloud, select_face, stamp_ns
from .stop_yolo import RoadUserYolo, StopYolo, YOLO11N_SHA256


class ObjectObserver(Node):
    def __init__(self):
        super().__init__('sly_object_observer')
        platform = self.declare_parameter('platform', 'e4').value
        topics = {'e4': ('/oak/rgb/image_raw', '/oak/rgb/camera_info', '/ouster/points'),
                  'sim': ('/camera/image_raw', '/camera/camera_info', '/scan/points')}
        image, info, points = topics[platform]
        self.platform = platform
        weights = self.declare_parameter('weights', 'results/milestone4_stop_sign/models/yolo11n.pt').value
        device = self.declare_parameter('device','cpu').value
        self.road_weights = self.declare_parameter('road_user_weights','').value
        self.detector = RoadUserYolo(weights,self.road_weights,device) if self.road_weights else StopYolo(weights,device)
        self.candidates = self.create_publisher(DiagnosticArray,'/sly/objects/raw_candidates',5)
        self.model_status = self.create_publisher(String,'/sly/objects/model_status',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        meta = {"ready":True, "stop_sha256":YOLO11N_SHA256, "road_user_sha256":None}
        if self.road_weights:
            meta.update(road_user_sha256=self.detector.sha256,
                        road_user_metadata_sha256=self.detector.metadata_sha256,
                        road_user_roi_sha256=self.detector.roi_sha256,
                        road_user_roi_version=self.detector.roi_version,
                        road_classes=["person","traffic_cone"],
                        confidence=self.detector.threshold,imgsz=self.detector.imgsz,dark_imgsz=self.detector.dark_imgsz)
        self.model_status.publish(String(data=json.dumps(meta)))
        self.timing = self.create_publisher(DiagnosticArray,'/sly/objects/timing',5)
        self.last_image_ns = None
        self.pending_replacements = 0
        self.camera_info_misses = 0
        self.bridge = CvBridge()
        self.tracks = self.create_publisher(DiagnosticArray, '/sly/objects/observations', 5)
        self.debug = self.create_publisher(Image, '/sly/objects/debug_image', 2)
        self.stop_observations = self.create_publisher(DiagnosticArray, '/sly/objects/stop_observations', 5)
        self.branch_status = self.create_publisher(DiagnosticArray, '/sly/objects/branch_status', 5)
        self.aux_job = None
        self.aux_condition = threading.Condition()
        self.clouds = deque(maxlen=8)
        self.infos = deque(maxlen=12)
        self.pending = None
        self.busy = threading.Condition()
        self.closed = False
        # The Highbay bridge offers reliable camera and scan streams. The OAK and
        # Ouster drivers on e4 can offer sensor-data QoS. Keep only the latest RGB job.
        input_qos = QoSProfile(depth=2) if platform == 'sim' else qos_profile_sensor_data
        self.create_subscription(CameraInfo,info,lambda m:self.infos.append(m),input_qos)
        self.create_subscription(PointCloud2,points,lambda m:self.clouds.append(m),input_qos)
        self.create_subscription(Image,image,self.on_image,input_qos)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.aux_worker = None
        if self.platform == 'e4' and self.road_weights:
            self.aux_worker = threading.Thread(target=self.road_work, daemon=True)
            self.aux_worker.start()
        self.worker.start()

    def on_image(self, msg):
        ts = stamp_ns(msg)
        gap = None if self.last_image_ns is None else (ts-self.last_image_ns)*1e-6
        self.last_image_ns = ts
        cam = min(self.infos, key=lambda c: abs(ts-stamp_ns(c)), default=None)
        if cam is None or (cam.header.frame_id != msg.header.frame_id or
                (cam.width,cam.height) != (msg.width,msg.height) or abs(stamp_ns(cam)-ts)>100_000_000):
            self.camera_info_misses += 1
            if self.platform != 'e4':
                return
            cam = None
        scan_midpoint_ns = 50_000_000 if self.platform=='e4' else 0
        cloud = min(self.clouds,key=lambda m:abs(ts-stamp_ns(m)-scan_midpoint_ns)) if self.clouds else None
        with self.busy:
            if self.pending is not None:
                self.pending_replacements += 1
            self.pending = msg, cam, cloud, (time.monotonic(), self.get_clock().now().nanoseconds, gap)
            self.busy.notify()

    def work(self):
        while True:
            with self.busy:
                self.busy.wait_for(lambda: self.pending is not None or self.closed)
                if self.closed:
                    return
                msg,cam,cloud,receipt = self.pending
                self.pending=None
            try:
                self.process(msg,cam,cloud,receipt)
            except Exception as exc:
                self.branch(msg, 'stop_detector', str(exc))
                self.get_logger().error(f'Object observation failed: {exc}',throttle_duration_sec=2.)

    def branch(self, msg, name, reason='OK'):
        row = DiagnosticStatus(name=name, message=reason,
                               level=DiagnosticStatus.OK if reason=='OK' else DiagnosticStatus.WARN)
        self.branch_status.publish(DiagnosticArray(header=msg.header, status=[row]))

    def road_work(self):
        while True:
            with self.aux_condition:
                self.aux_condition.wait_for(lambda: self.aux_job is not None or self.closed)
                if self.closed:
                    return
                job, self.aux_job = self.aux_job, None
            msg, bgr, original, stop_rows, canvas, receipt, begin = job
            try:
                detections, raw = self.detector.road_detections(bgr, original)
                self.publish_raw(msg, raw)
                self.publish_results(msg, bgr, [d for d in detections if d['class_name'] != 'stop sign'],
                                     None, None, receipt, begin, stop_rows, canvas)
                self.branch(msg, 'road_users')
            except Exception as exc:
                self.branch(msg, 'road_users', str(exc))
                self.get_logger().warning(f'Road-user branch delayed: {exc}', throttle_duration_sec=2.)

    def process(self, msg, cam, cloud, receipt):
        begin = time.monotonic()
        ts = stamp_ns(msg)
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        canvas = bgr.copy() if self.debug.get_subscription_count() else None
        if self.aux_worker:
            original = self.detector.stop.detect(bgr)
            stops = [d for d in original if d['class_name']=='stop sign']
            rows = self.publish_results(msg, bgr, stops, cam, cloud, receipt, begin, [], canvas, stop_only=True)
            with self.aux_condition:
                self.aux_job = (msg, bgr, original, rows, canvas, receipt, begin)
                self.aux_condition.notify()
            return
        if self.road_weights:
            detections, raw = self.detector.detect_with_candidates(bgr)
        else:
            detections = self.detector.detect(bgr)
            raw = [dict(d,source="coco_yolo11n") for d in detections]
        self.publish_raw(msg, raw)
        self.publish_results(msg, bgr, detections, cam, cloud, receipt, begin, [], canvas)

    def publish_raw(self, msg, raw):
        if self.candidates.get_subscription_count():
            candidates = DiagnosticArray(header=msg.header)
            for d in raw:
                entry = DiagnosticStatus(name=d['class_name'],hardware_id=msg.header.frame_id,message=d['source'])
                entry.values = [KeyValue(key=k,value=json.dumps(d[k])) for k in ('confidence','xyxy')]
                entry.values.append(KeyValue(key='source',value=d['source']))
                candidates.status.append(entry)
            self.candidates.publish(candidates)
    def publish_results(self, msg, bgr, detections, cam, cloud, receipt, begin, initial, canvas, stop_only=False):
        ts = stamp_ns(msg)
        array = DiagnosticArray(header=msg.header, status=list(initial))
        projected = None
        problem = 'NO_CAMERA_INFO' if cam is None else 'NO_CLOUD'
        if any(d['class_name']=='stop sign' for d in detections) and cloud is not None and cam is not None:
            if abs(ts-stamp_ns(cloud))<=150_000_000:
                try:
                    projected = project_cloud(cloud,cam,self.platform)
                except ValueError as exc:
                    problem=str(exc)
            else:
                problem='CLOUD_STALE'
        for det in detections:
            name = det['class_name']
            result = dict(valid=False,reason=problem if name=='stop sign' else 'DETECTION_ONLY')
            if name=='stop sign' and projected is not None:
                result, indices = select_face(projected,det['xyxy'],ts,bgr=bgr)
                if canvas is not None:
                    for u,v in projected.uv[indices].astype(int)[::2]:
                        cv2.circle(canvas,(u,v),2,(0,255,0),-1)
            values = dict(result,range_scan_stamp_ns=stamp_ns(cloud) if cloud is not None else None,confidence=float(det['confidence']),xyxy=det['xyxy'])
            if name == 'stop sign':
                values['box_height_fraction'] = max(0., det['xyxy'][3] - det['xyxy'][1]) / msg.height
                if result.get('face_red_fraction') is None:
                    from .stop_range import red_fraction
                    values['face_red_fraction'] = red_fraction(bgr, det['xyxy'])
            status = DiagnosticStatus(name=name,hardware_id=msg.header.frame_id,message=result['reason'])
            status.values = [KeyValue(key=k,value=json.dumps(v) if not isinstance(v,str) else v)
                             for k,v in values.items()]
            array.status.append(status)
            if canvas is not None:
                x,y,r,b=map(int,det['xyxy'])
                colour = {'stop sign':(0,190,255),'person':(50,230,80),'traffic_cone':(220,130,255)}[name]
                cv2.rectangle(canvas,(x,y),(r,b),colour,2)
                label = f"{name} {det['confidence']:.2f}"
                if result['valid']:
                    label += f"  {result['forward_m']:.2f} m"
                cv2.putText(canvas,label,(max(0,x-30),max(16,y-5)),0,.5,(0,225,255),1)
        if stop_only or not self.aux_worker:
            stops = [s for s in array.status if s.name=='stop sign']
            self.stop_observations.publish(DiagnosticArray(header=msg.header, status=stops))
            self.branch(msg, 'stop_detector')
            if stop_only:
                return stops
        self.tracks.publish(array)
        if self.timing.get_subscription_count():
            end = time.monotonic()
            timing = dict(image_gap_ms=receipt[2], capture_to_receipt_ms=(receipt[1]-ts)*1e-6,
                          worker_wait_ms=(begin-receipt[0])*1000, processing_wall_ms=(end-begin)*1000,
                          capture_to_publish_ms=(self.get_clock().now().nanoseconds-ts)*1e-6,
                          replaced_pending=self.pending_replacements, camera_info_misses=self.camera_info_misses)
            row = DiagnosticStatus(name='sly/objects/timing',message='RGB_CAPTURE_TO_DETECTIONS')
            row.values = [KeyValue(key=k,value=json.dumps(v)) for k,v in timing.items()]
            self.timing.publish(DiagnosticArray(header=msg.header,status=[row]))
        if canvas is not None:
            out=self.bridge.cv2_to_imgmsg(canvas,'bgr8')
            out.header=msg.header
            self.debug.publish(out)

    def close(self):
        with self.busy:
            self.closed=True
            self.busy.notify()
        with self.aux_condition:
            self.aux_condition.notify_all()
        self.worker.join()
        if self.aux_worker:
            self.aux_worker.join()


def main():
    rclpy.init()
    node=ObjectObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
