from __future__ import annotations

import json
import math
import os
from typing import Any, cast

from ament_index_python.packages import get_package_share_directory
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge

from gem_lane_control.bev_geometry import IntrinsicsBevConfig, ground_rectangle_src_from_intrinsics
from gem_lane_control.lane_fit import LaneFitResult, lane_fit
from gem_lane_control.simple_enet import SimpleENet


_MODEL_W = 640
_MODEL_H = 384
# Image size matching the original BEV calibration.
_CALIB_W = 640
_CALIB_H = 360

_PIPELINE_OK = True
_PIPELINE_ERR = ''
try:
    import cv2
    import torch
except ImportError as exc:
    _PIPELINE_OK = False
    _PIPELINE_ERR = str(exc)
    cv2 = None
    torch = None


class LanePerception(Node):
    def __init__(self):
        super().__init__('lane_perception')
        self.declare_parameter('camera_topic', '/zed/zed_node/rgb/image_rect_color')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/camera_info')
        self.declare_parameter('lane_heading_topic', '/gem_lane_control/lane_heading')
        self.declare_parameter('lane_valid_topic', '/gem_lane_control/lane_valid')
        self.declare_parameter('bev_image_topic', '/gem_lane_control/bev_image')
        self.declare_parameter('checkpoint_path', '')
        self.declare_parameter('bev_config_path', '')
        self.declare_parameter('use_intrinsics_bev', False)
        self.declare_parameter('camera_height_m', 1.2)
        self.declare_parameter('camera_pitch_down_deg', 5.0)
        self.declare_parameter('bev_ground_near_m', 1.5)
        self.declare_parameter('bev_ground_far_m', 8.0)
        self.declare_parameter('bev_ground_width_m', 3.2)
        self.declare_parameter('bev_lateral_offset_m', 0.0)
        self.declare_parameter('bev_output_width', 640)
        self.declare_parameter('bev_output_height', 640)
        self.declare_parameter('show_debug_window', False)

        self._bridge = CvBridge()
        self._model = None
        self._device = None
        self._bev_src = None
        self._bev_w = int(self.get_parameter('bev_output_width').value)
        self._bev_h = int(self.get_parameter('bev_output_height').value)
        self._m_per_px_x = 1.0
        self._m_per_px_y = 1.0
        self._use_intrinsics_bev = bool(self.get_parameter('use_intrinsics_bev').value)
        self._intrinsics_bev_cfg = IntrinsicsBevConfig(
            camera_height_m=float(self.get_parameter('camera_height_m').value),
            camera_pitch_down_deg=float(self.get_parameter('camera_pitch_down_deg').value),
            ground_near_m=float(self.get_parameter('bev_ground_near_m').value),
            ground_far_m=float(self.get_parameter('bev_ground_far_m').value),
            ground_width_m=float(self.get_parameter('bev_ground_width_m').value),
            lateral_offset_m=float(self.get_parameter('bev_lateral_offset_m').value),
        )
        self._show_debug_window = bool(self.get_parameter('show_debug_window').value)

        self._heading_pub = self.create_publisher(
            Float32, str(self.get_parameter('lane_heading_topic').value), 10
        )
        self._valid_pub = self.create_publisher(
            Bool, str(self.get_parameter('lane_valid_topic').value), 10
        )
        self._bev_pub = self.create_publisher(
            Image, str(self.get_parameter('bev_image_topic').value), 1
        )
        self._mask_pub = self.create_publisher(Image, '/gem_lane_control/raw_mask', 1)
        self._roi_pub = self.create_publisher(Image, '/gem_lane_control/bev_roi', 1)
        self._bev_raw_pub = self.create_publisher(Image, '/gem_lane_control/bev_raw', 1)
        self.create_subscription(
            Image,
            str(self.get_parameter('camera_topic').value),
            self._image_callback,
            1,
        )
        if self._use_intrinsics_bev:
            self.create_subscription(
                CameraInfo,
                str(self.get_parameter('camera_info_topic').value),
                self._camera_info_callback,
                1,
            )

        if not _PIPELINE_OK:
            self.get_logger().error(f'Lane perception dependencies unavailable: {_PIPELINE_ERR}')
        else:
            self._load_model()
            self._load_bev_config()

    def _share_file(self, *parts: str) -> str:
        return os.path.join(get_package_share_directory('gem_lane_control'), *parts)

    def _load_model(self) -> None:
        if torch is None:
            return
        configured = str(self.get_parameter('checkpoint_path').value)
        checkpoint_path = configured or self._share_file('data', 'checkpoints', 'epoch100.pth')
        try:
            self._device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
            model = SimpleENet()
            state_dict = torch.load(checkpoint_path, map_location=self._device, weights_only=True)
            state_dict = self._normalize_state_dict(state_dict)
            if 'initial_block.acti.weight' in state_dict and tuple(state_dict['initial_block.acti.weight'].shape) == (1,):
                model.initial_block.acti = torch.nn.PReLU()
            model.load_state_dict(state_dict)
            model.to(self._device).eval()
            self._model = model
            self.get_logger().info(f'Loaded lane model on {self._device}: {checkpoint_path}')
        except Exception as exc:
            self.get_logger().error(f'Could not load lane model from {checkpoint_path}: {exc}')

    def _normalize_state_dict(self, checkpoint: Any) -> dict[str, Any]:
        state_dict = checkpoint
        if isinstance(checkpoint, dict):
            state_dict = checkpoint.get('state_dict', checkpoint.get('model_state_dict', checkpoint))
        normalized = {}
        for key, value in state_dict.items():
            key = key.removeprefix('module.')
            key = key.replace('initial_block.bn.', 'initial_block.batch_norm.')
            key = key.replace('initial_block.act.', 'initial_block.acti.')
            normalized[key] = value
        return normalized

    def _load_bev_config(self) -> None:
        configured = str(self.get_parameter('bev_config_path').value)
        bev_path = configured or self._share_file('data', 'bev_config.json')
        try:
            with open(bev_path, encoding='utf-8') as handle:
                cfg = json.load(handle)
            self._bev_src = np.array(cfg['src'], dtype=np.float32)
            if 'unit_conversion_factor' in cfg:
                ucf = cfg['unit_conversion_factor']
                if isinstance(ucf, list):
                    self._m_per_px_y = float(ucf[0])
                    self._m_per_px_x = float(ucf[1] if len(ucf) > 1 else ucf[0])
                else:
                    self._m_per_px_x = float(ucf)
                    self._m_per_px_y = float(ucf)
            elif 'bev_world_dim' in cfg:
                bev_world_h, bev_world_w = cfg['bev_world_dim']
                self._m_per_px_y = float(bev_world_h) / float(self._bev_h)
                self._m_per_px_x = float(bev_world_w) / float(self._bev_w)
            self.get_logger().info(f'Loaded BEV config: {bev_path}')
        except Exception as exc:
            self.get_logger().error(f'Could not load BEV config from {bev_path}: {exc}')

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        if not self._use_intrinsics_bev:
            return
        try:
            fx = float(msg.k[0])
            fy = float(msg.k[4])
            cx = float(msg.k[2])
            cy = float(msg.k[5])
            self._bev_src = ground_rectangle_src_from_intrinsics(fx, fy, cx, cy, self._intrinsics_bev_cfg)
            self._m_per_px_x = self._intrinsics_bev_cfg.ground_width_m / float(self._bev_w)
            self._m_per_px_y = (
                self._intrinsics_bev_cfg.ground_far_m - self._intrinsics_bev_cfg.ground_near_m
            ) / float(self._bev_h)
        except Exception as exc:
            self.get_logger().warn(f'Could not update intrinsics BEV from CameraInfo: {exc}')

    def _publish_valid(self, valid: bool) -> None:
        self._valid_pub.publish(Bool(data=valid))

    def _infer_lane_mask(self, image: np.ndarray) -> np.ndarray | None:
        if cv2 is None or torch is None or self._model is None or self._device is None:
            return None
        resized = cv2.resize(image, (_MODEL_W, _MODEL_H), interpolation=cv2.INTER_LINEAR)
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
        normalized = gray.astype(np.float32) / 255.0
        tensor = torch.from_numpy(normalized).unsqueeze(0).unsqueeze(0).to(self._device)
        with torch.no_grad():
            output = self._model(tensor)
        pred = output.argmax(dim=1).squeeze(0).cpu().numpy().astype(np.uint8)
        pred = cv2.resize(pred, (_CALIB_W, _CALIB_H), interpolation=cv2.INTER_NEAREST)
        return pred * 255

    def _bev_warp(self, mask: np.ndarray) -> np.ndarray | None:
        if cv2 is None or self._bev_src is None:
            return None
        src = self._bev_src[[3, 2, 1, 0]]
        dst = np.array(
            [
                (0, 0),
                (0, self._bev_h),
                (self._bev_w, self._bev_h),
                (self._bev_w, 0),
            ],
            dtype=np.float32,
        )
        matrix = cv2.getPerspectiveTransform(src, dst)
        return cv2.warpPerspective(mask, matrix, (self._bev_w, self._bev_h))

    def _publish_bev(self, binary_bev: np.ndarray, fit: LaneFitResult | None) -> None:
        if cv2 is None:
            return
        bev_bgr = cv2.cvtColor(binary_bev, cv2.COLOR_GRAY2BGR)
        height, width = bev_bgr.shape[:2]
        if fit is not None:
            ploty = fit['ploty']
            left_x = np.polyval(fit['left_fit'], ploty)
            right_x = np.polyval(fit['right_fit'], ploty)
            center_x = (left_x + right_x) / 2.0
            for xs, color in ((left_x, (255, 60, 60)), (right_x, (60, 60, 255)), (center_x, (0, 255, 255))):
                pts = np.stack((xs, ploty), axis=1).astype(np.int32)
                cv2.polylines(bev_bgr, [pts], isClosed=False, color=color, thickness=3)
        cv2.drawMarker(
            bev_bgr,
            (width // 2, height - 1),
            (255, 0, 255),
            cv2.MARKER_TRIANGLE_UP,
            markerSize=24,
            thickness=3,
        )
        if self._show_debug_window:
            cv2.imshow('E2 BEV lane', bev_bgr)
            cv2.waitKey(1)
        try:
            msg = self._bridge.cv2_to_imgmsg(bev_bgr, 'bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self._bev_pub.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'Could not publish BEV image: {exc}')

    def _image_callback(self, msg: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            # ROI overlay: trapezoid on original image (same as cv_lane_perception)
            if cv2 is not None and self._bev_src is not None:
                try:
                    roi_img = cv2.resize(image, (_CALIB_W, _CALIB_H), interpolation=cv2.INTER_LINEAR)
                    pts = self._bev_src.astype(np.int32).reshape((-1, 1, 2))
                    cv2.polylines(roi_img, [pts[[3, 2, 1, 0]]], isClosed=True,
                                  color=(0, 255, 0), thickness=2)
                    for i, pt in enumerate(self._bev_src.astype(np.int32)):
                        cv2.circle(roi_img, tuple(pt), 6, (0, 0, 255), -1)
                        cv2.putText(roi_img, str(i), tuple(pt + 8),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                    roi_msg = self._bridge.cv2_to_imgmsg(roi_img, 'bgr8')
                    roi_msg.header.stamp = msg.header.stamp
                    self._roi_pub.publish(roi_msg)
                except Exception:
                    pass
            # Publish BEV warp of original color image
            if cv2 is not None and self._bev_src is not None:
                try:
                    img_resized = cv2.resize(image, (_CALIB_W, _CALIB_H), interpolation=cv2.INTER_LINEAR)
                    src = self._bev_src[[3, 2, 1, 0]]
                    dst = np.array([(0, 0), (0, self._bev_h), (self._bev_w, self._bev_h), (self._bev_w, 0)], dtype=np.float32)
                    M = cv2.getPerspectiveTransform(src, dst)
                    bev_raw = cv2.warpPerspective(img_resized, M, (self._bev_w, self._bev_h))
                    raw_msg = self._bridge.cv2_to_imgmsg(bev_raw, 'bgr8')
                    raw_msg.header.stamp = msg.header.stamp
                    self._bev_raw_pub.publish(raw_msg)
                    if self._show_debug_window:
                        cv2.imshow('E2 BEV raw', bev_raw)
                        cv2.waitKey(1)
                except Exception:
                    pass
            mask = self._infer_lane_mask(cast(np.ndarray, image))
            if mask is None:
                self._publish_valid(False)
                return
            # Publish raw CNN mask before BEV warp
            try:
                ros_mask = self._bridge.cv2_to_imgmsg(mask, 'mono8')
                ros_mask.header.stamp = msg.header.stamp
                self._mask_pub.publish(ros_mask)
            except Exception:
                pass
            binary_bev = self._bev_warp(mask)
            if binary_bev is None:
                self._publish_valid(False)
                return
            fit = lane_fit(binary_bev)
            self._publish_bev(binary_bev, fit)
            if fit is None:
                self._publish_valid(False)
                return
            center_poly = np.add(fit['left_fit'], fit['right_fit']) / 2.0
            slope = float(np.polyval(np.polyder(center_poly), binary_bev.shape[0]))
            scaled_slope = slope * (self._m_per_px_x / self._m_per_px_y)
            heading = float(-math.atan(scaled_slope))
            self._heading_pub.publish(Float32(data=heading))
            self._publish_valid(True)
        except Exception as exc:
            self.get_logger().warn(f'Lane perception error: {exc}')
            self._publish_valid(False)


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = LanePerception()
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
