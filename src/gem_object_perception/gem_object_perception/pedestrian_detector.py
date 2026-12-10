from __future__ import annotations

from typing import Any

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from gem_object_perception.detection_utils import (
    Detection,
    InferenceThrottle,
    cv2,
    draw_detections,
    draw_status,
    non_max_suppression,
)


try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None


class PedestrianDetector(Node):
    def __init__(self):
        super().__init__('pedestrian_detector')
        self.declare_parameter('camera_topic', '/zed/zed_node/rgb_raw/image_raw_color')
        self.declare_parameter('annotated_image_topic', '/gem_object_perception/pedestrians/annotated_image')
        self.declare_parameter('inference_rate_hz', 5.0)
        self.declare_parameter('confidence_threshold', 0.0)
        self.declare_parameter('nms_overlap_threshold', 0.35)
        self.declare_parameter('hit_threshold', 0.0)
        self.declare_parameter('scale', 1.05)

        self._bridge = CvBridge() if CvBridge is not None else None
        self._throttle = InferenceThrottle(float(self.get_parameter('inference_rate_hz').value))
        self._confidence_threshold = float(self.get_parameter('confidence_threshold').value)
        self._nms_overlap_threshold = float(self.get_parameter('nms_overlap_threshold').value)
        self._hit_threshold = float(self.get_parameter('hit_threshold').value)
        self._scale = float(self.get_parameter('scale').value)
        self._hog = None
        self._unavailable_reason = ''

        if cv2 is None:
            self._unavailable_reason = 'OpenCV unavailable'
        elif self._bridge is None:
            self._unavailable_reason = 'cv_bridge unavailable'
        else:
            self._hog = cv2.HOGDescriptor()
            self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            self.get_logger().info('Pedestrian detector using OpenCV HOG people detector')

        self._publisher = self.create_publisher(
            Image,
            str(self.get_parameter('annotated_image_topic').value),
            10,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('camera_topic').value),
            self._image_callback,
            10,
        )

    def _detect(self, image: np.ndarray) -> list[Detection]:
        if self._hog is None:
            return []
        rects, weights = self._hog.detectMultiScale(
            image,
            hitThreshold=self._hit_threshold,
            winStride=(8, 8),
            padding=(8, 8),
            scale=self._scale,
        )
        detections: list[Detection] = []
        for rect, weight in zip(rects, weights):
            confidence = float(np.asarray(weight).reshape(-1)[0])
            if confidence < self._confidence_threshold:
                continue
            x, y, width, height = (int(value) for value in rect)
            detections.append(Detection('person', confidence, x, y, width, height))
        return non_max_suppression(detections, self._nms_overlap_threshold)

    def _publish_image(self, image: np.ndarray, header: Any) -> None:
        if self._bridge is None:
            return
        msg = self._bridge.cv2_to_imgmsg(image, 'bgr8')
        msg.header = header
        self._publisher.publish(msg)

    def _image_callback(self, msg: Image) -> None:
        if not self._throttle.ready() or self._bridge is None:
            return
        try:
            image = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            if self._unavailable_reason:
                self._publish_image(draw_status(image, f'Pedestrian detector: {self._unavailable_reason}'), msg.header)
                return
            detections = self._detect(image)
            annotated = draw_detections(image, detections, (0, 200, 0))
            self._publish_image(annotated, msg.header)
        except Exception as exc:
            self.get_logger().warn(f'Pedestrian detection error: {exc}')


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = PedestrianDetector()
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
