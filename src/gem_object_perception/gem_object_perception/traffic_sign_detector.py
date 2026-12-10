from __future__ import annotations

import os
from typing import Any

from ament_index_python.packages import get_package_share_directory
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

from gem_object_perception.detection_utils import Detection, InferenceThrottle, draw_detections, draw_status


try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None


try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


class TrafficSignDetector(Node):
    def __init__(self):
        super().__init__('traffic_sign_detector')
        self.declare_parameter('camera_topic', '/zed/zed_node/rgb_raw/image_raw_color')
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.declare_parameter('annotated_image_topic', '/gem_object_perception/traffic_signs/annotated_image')
        self.declare_parameter('detection_status_topic', '/gem_object_perception/traffic_signs/detected')
        self.declare_parameter('stop_detected_topic', '/gem_object_perception/traffic_signs/stop_detected')
        self.declare_parameter('stop_distance_topic', '/gem_object_perception/traffic_signs/stop_distance_m')
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.35)
        self.declare_parameter('inference_rate_hz', 5.0)
        self.declare_parameter('image_size', 640)
        self.declare_parameter('stop_label_keywords', ['stop'])
        self.declare_parameter('depth_sample_fraction', 0.35)
        self.declare_parameter('depth_percentile', 30.0)

        self._bridge = CvBridge() if CvBridge is not None else None
        self._throttle = InferenceThrottle(float(self.get_parameter('inference_rate_hz').value))
        self._confidence_threshold = float(self.get_parameter('confidence_threshold').value)
        self._image_size = int(self.get_parameter('image_size').value)
        self._stop_keywords = tuple(
            str(keyword).lower() for keyword in self.get_parameter('stop_label_keywords').value
        )
        self._depth_sample_fraction = max(0.05, min(1.0, float(self.get_parameter('depth_sample_fraction').value)))
        self._depth_percentile = max(0.0, min(100.0, float(self.get_parameter('depth_percentile').value)))
        self._latest_depth: np.ndarray | None = None
        self._model = None
        self._unavailable_reason = ''

        model_path = self._resolve_model_path(str(self.get_parameter('model_path').value))
        if self._bridge is None:
            self._unavailable_reason = 'cv_bridge unavailable'
        elif YOLO is None:
            self._unavailable_reason = 'ultralytics unavailable'
        elif not model_path:
            self._unavailable_reason = 'model_path not set'
        elif not os.path.exists(model_path):
            self._unavailable_reason = f'model not found: {model_path}'
        else:
            try:
                self._model = YOLO(model_path)
                self.get_logger().info(f'Loaded traffic sign model: {model_path}')
            except Exception as exc:
                self._unavailable_reason = f'model load failed: {exc}'

        if self._unavailable_reason:
            self.get_logger().warn(f'Traffic sign detector unavailable: {self._unavailable_reason}')

        self._publisher = self.create_publisher(
            Image,
            str(self.get_parameter('annotated_image_topic').value),
            10,
        )
        self._detection_status_pub = self.create_publisher(
            Bool,
            str(self.get_parameter('detection_status_topic').value),
            10,
        )
        self._stop_detected_pub = self.create_publisher(
            Bool,
            str(self.get_parameter('stop_detected_topic').value),
            10,
        )
        self._stop_distance_pub = self.create_publisher(
            Float32,
            str(self.get_parameter('stop_distance_topic').value),
            10,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('camera_topic').value),
            self._image_callback,
            10,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('depth_topic').value),
            self._depth_callback,
            10,
        )

    def _resolve_model_path(self, configured_path: str) -> str:
        if configured_path:
            return configured_path
        try:
            return os.path.join(
                get_package_share_directory('gem_object_perception'),
                'model',
                'traffic_sign_detector.pt',
            )
        except Exception:
            return os.path.join(
                os.path.dirname(os.path.dirname(__file__)),
                'model',
                'traffic_sign_detector.pt',
            )

    def _detect(self, image: np.ndarray) -> list[Detection]:
        if self._model is None:
            return []
        results = self._model.predict(
            source=image,
            imgsz=self._image_size,
            conf=self._confidence_threshold,
            verbose=False,
        )
        detections: list[Detection] = []
        for result in results:
            names = getattr(result, 'names', getattr(self._model, 'names', {}))
            boxes = getattr(result, 'boxes', None)
            if boxes is None:
                continue
            for box in boxes:
                xyxy = box.xyxy[0].detach().cpu().numpy()
                confidence = float(box.conf[0].detach().cpu().item())
                class_id = int(box.cls[0].detach().cpu().item())
                label = str(names.get(class_id, class_id)) if isinstance(names, dict) else str(class_id)
                x1, y1, x2, y2 = (int(value) for value in xyxy)
                detections.append(Detection(label, confidence, x1, y1, x2 - x1, y2 - y1))
        return detections

    def _publish_image(self, image: np.ndarray, header: Any) -> None:
        if self._bridge is None:
            return
        msg = self._bridge.cv2_to_imgmsg(image, 'bgr8')
        msg.header = header
        self._publisher.publish(msg)

    def _depth_callback(self, msg: Image) -> None:
        if self._bridge is None:
            return
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            self._latest_depth = np.asarray(depth)
        except Exception as exc:
            self.get_logger().warn(f'Depth image conversion error: {exc}')

    def _is_stop_detection(self, detection: Detection) -> bool:
        label = detection.label.lower()
        return any(keyword in label for keyword in self._stop_keywords)

    def _estimate_distance_m(self, detection: Detection) -> float | None:
        if self._latest_depth is None:
            return None

        depth = self._latest_depth
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        height, width = depth.shape[:2]

        center_x = detection.x + detection.width * 0.5
        center_y = detection.y + detection.height * 0.5
        sample_w = max(3, int(detection.width * self._depth_sample_fraction))
        sample_h = max(3, int(detection.height * self._depth_sample_fraction))
        x1 = max(0, int(center_x - sample_w * 0.5))
        x2 = min(width, int(center_x + sample_w * 0.5))
        y1 = max(0, int(center_y - sample_h * 0.5))
        y2 = min(height, int(center_y + sample_h * 0.5))
        if x2 <= x1 or y2 <= y1:
            return None

        crop = depth[y1:y2, x1:x2].astype(np.float32)
        finite = crop[np.isfinite(crop)]
        if finite.size == 0:
            return None
        if np.max(finite) > 100.0:
            finite = finite / 1000.0
        valid = finite[finite > 0.1]
        if valid.size == 0:
            return None
        return float(np.percentile(valid, self._depth_percentile))

    def _publish_detection_status(self, detections: list[Detection]) -> None:
        self._detection_status_pub.publish(Bool(data=bool(detections)))

    def _publish_stop_status(self, detections: list[Detection]) -> None:
        stop_distances = [
            distance
            for detection in detections
            if self._is_stop_detection(detection)
            for distance in [self._estimate_distance_m(detection)]
            if distance is not None
        ]
        detected = bool(stop_distances)
        self._stop_detected_pub.publish(Bool(data=detected))
        self._stop_distance_pub.publish(Float32(data=min(stop_distances) if detected else float('inf')))

    def _image_callback(self, msg: Image) -> None:
        if not self._throttle.ready() or self._bridge is None:
            return
        try:
            image = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            if self._unavailable_reason:
                self._publish_image(draw_status(image, f'Traffic sign detector: {self._unavailable_reason}'), msg.header)
                self._publish_detection_status([])
                self._publish_stop_status([])
                return
            detections = self._detect(image)
            self._publish_detection_status(detections)
            self._publish_stop_status(detections)
            annotated = draw_detections(image, detections, (0, 0, 255))
            self._publish_image(annotated, msg.header)
        except Exception as exc:
            self.get_logger().warn(f'Traffic sign detection error: {exc}')


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = TrafficSignDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
