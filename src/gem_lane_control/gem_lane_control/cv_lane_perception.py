from __future__ import annotations

import json
import math
import os
from typing import Any

from ament_index_python.packages import get_package_share_directory
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge

from gem_lane_control.bev_geometry import IntrinsicsBevConfig, ground_rectangle_src_from_intrinsics
from gem_lane_control.lane_fit import LaneFitResult, lane_fit

# Image size matching the original BEV calibration.
_CALIB_W = 640
_CALIB_H = 360


class CvLanePerception(Node):
    """Lane perception using traditional CV white-line detection.

    Heading mode (use_pure_pursuit parameter):
      False (default) — atan(centre-polynomial slope) at vehicle position,
                        identical to the CNN node. Good for initial rosbag testing.
      True            — Pure Pursuit on the centre polynomial with a configurable
                        lookahead distance.
    """

    def __init__(self) -> None:
        super().__init__('cv_lane_perception')

        # ── ROS topics ──────────────────────────────────────────────────────
        self.declare_parameter('camera_topic', '/zed/zed_node/rgb/image_rect_color')
        self.declare_parameter('camera_info_topic', '/zed/zed_node/rgb/camera_info')
        self.declare_parameter('lane_heading_topic', '/gem_lane_control/lane_heading')
        self.declare_parameter('lane_valid_topic', '/gem_lane_control/lane_valid')
        self.declare_parameter('bev_image_topic', '/gem_lane_control/bev_image')

        # ── BEV transform ───────────────────────────────────────────────────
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
        self.declare_parameter('m_per_px', 0.005)

        # ── White-line detection ─────────────────────────────────────────────
        self.declare_parameter('white_l_min', 160)   # HLS L lower bound
        self.declare_parameter('white_s_max', 50)    # HLS S upper bound
        self.declare_parameter('use_canny', True)    # add Canny within white regions
        self.declare_parameter('canny_low', 50)
        self.declare_parameter('canny_high', 150)

        # ── Heading mode ─────────────────────────────────────────────────────
        self.declare_parameter('use_pure_pursuit', False)
        self.declare_parameter('lookahead_m', 1.0)   # only used when use_pure_pursuit=True
        self.declare_parameter('wheelbase_m', 1.75)  # GEM e2 wheelbase [m]

        self.declare_parameter('show_debug_window', False)

        # Cache scalars
        self._bev_w = int(self.get_parameter('bev_output_width').value)
        self._bev_h = int(self.get_parameter('bev_output_height').value)
        self._m_per_px = float(self.get_parameter('m_per_px').value)
        self._m_per_px_x = self._m_per_px
        self._m_per_px_y = self._m_per_px
        self._show_debug = bool(self.get_parameter('show_debug_window').value)
        self._white_l_min = int(self.get_parameter('white_l_min').value)
        self._white_s_max = int(self.get_parameter('white_s_max').value)
        self._use_canny = bool(self.get_parameter('use_canny').value)
        self._canny_low = int(self.get_parameter('canny_low').value)
        self._canny_high = int(self.get_parameter('canny_high').value)
        self._use_pure_pursuit = bool(self.get_parameter('use_pure_pursuit').value)
        self._lookahead_m = float(self.get_parameter('lookahead_m').value)
        self._wheelbase_m = float(self.get_parameter('wheelbase_m').value)
        self._use_intrinsics_bev = bool(self.get_parameter('use_intrinsics_bev').value)
        self._intrinsics_bev_cfg = IntrinsicsBevConfig(
            camera_height_m=float(self.get_parameter('camera_height_m').value),
            camera_pitch_down_deg=float(self.get_parameter('camera_pitch_down_deg').value),
            ground_near_m=float(self.get_parameter('bev_ground_near_m').value),
            ground_far_m=float(self.get_parameter('bev_ground_far_m').value),
            ground_width_m=float(self.get_parameter('bev_ground_width_m').value),
            lateral_offset_m=float(self.get_parameter('bev_lateral_offset_m').value),
        )

        self._bridge = CvBridge()
        self._bev_src: np.ndarray | None = None
        self._load_bev_config()

        self._heading_pub = self.create_publisher(
            Float32, str(self.get_parameter('lane_heading_topic').value), 10)
        self._valid_pub = self.create_publisher(
            Bool, str(self.get_parameter('lane_valid_topic').value), 10)
        self._bev_pub = self.create_publisher(
            Image, str(self.get_parameter('bev_image_topic').value), 1)
        self._mask_pub = self.create_publisher(
            Image, '/gem_lane_control/raw_mask', 1)
        self._roi_pub = self.create_publisher(
            Image, '/gem_lane_control/bev_roi', 1)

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

        mode = 'pure_pursuit' if self._use_pure_pursuit else 'atan_slope'
        self.get_logger().info(
            f'CV lane perception ready — heading_mode={mode}, '
            f'white_l_min={self._white_l_min}, white_s_max={self._white_s_max}, '
            f'use_canny={self._use_canny}'
        )

    # ── Init helpers ────────────────────────────────────────────────────────

    def _share_file(self, *parts: str) -> str:
        return os.path.join(get_package_share_directory('gem_lane_control'), *parts)

    def _load_bev_config(self) -> None:
        configured = str(self.get_parameter('bev_config_path').value)
        bev_path = configured or self._share_file('data', 'bev_config.json')
        try:
            with open(bev_path, encoding='utf-8') as f:
                cfg = json.load(f)
            self._bev_src = np.array(cfg['src'], dtype=np.float32)
            if 'unit_conversion_factor' in cfg:
                ucf = cfg['unit_conversion_factor']
                if isinstance(ucf, list):
                    self._m_per_px_y = float(ucf[0])
                    self._m_per_px_x = float(ucf[1] if len(ucf) > 1 else ucf[0])
                    self._m_per_px = self._m_per_px_y
                else:
                    self._m_per_px = float(ucf)
                    self._m_per_px_x = self._m_per_px
                    self._m_per_px_y = self._m_per_px
            elif 'bev_world_dim' in cfg:
                bev_world_h, bev_world_w = cfg['bev_world_dim']
                self._m_per_px_y = float(bev_world_h) / float(self._bev_h)
                self._m_per_px_x = float(bev_world_w) / float(self._bev_w)
                self._m_per_px = self._m_per_px_y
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
            self._m_per_px = self._m_per_px_y
        except Exception as exc:
            self.get_logger().warn(f'Could not update intrinsics BEV from CameraInfo: {exc}')

    # ── CV lane mask ────────────────────────────────────────────────────────

    def _detect_lane_mask(self, image: np.ndarray) -> np.ndarray:
        """Return binary (0/255) mask of white lane markings.

        The image is resized to _CALIB_W x _CALIB_H so the BEV homography
        applies without scaling errors.

        Detection:
          1. HLS colour threshold  — bright (high L), desaturated (low S) pixels.
          2. Canny within white    — structural edges kept only inside the colour
                                     mask to suppress road-surface noise.
        """
        resized = cv2.resize(image, (_CALIB_W, _CALIB_H))

        hls = cv2.cvtColor(resized, cv2.COLOR_BGR2HLS)
        l_ch = hls[:, :, 1]
        s_ch = hls[:, :, 2]
        white_mask = np.zeros(l_ch.shape, dtype=np.uint8)
        white_mask[(l_ch >= self._white_l_min) & (s_ch <= self._white_s_max)] = 255

        if not self._use_canny:
            return white_mask

        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blur, self._canny_low, self._canny_high)

        kernel = np.ones((5, 5), np.uint8)
        white_dilated = cv2.dilate(white_mask, kernel, iterations=1)
        lane_edges = cv2.bitwise_and(edges, white_dilated)
        return cv2.bitwise_or(white_mask, lane_edges)

    # ── BEV warp ────────────────────────────────────────────────────────────

    def _bev_warp(self, mask: np.ndarray) -> np.ndarray | None:
        if self._bev_src is None:
            return None
        src = self._bev_src[[3, 2, 1, 0]]
        dst = np.array(
            [(0, 0), (0, self._bev_h), (self._bev_w, self._bev_h), (self._bev_w, 0)],
            dtype=np.float32,
        )
        matrix = cv2.getPerspectiveTransform(src, dst)
        return cv2.warpPerspective(mask, matrix, (self._bev_w, self._bev_h))

    # ── Heading computation ──────────────────────────────────────────────────

    def _heading_atan_slope(self, fit: LaneFitResult) -> tuple[float, None]:
        """atan(slope) at the vehicle position — same method as the CNN node."""
        center_fit = (fit['left_fit'] + fit['right_fit']) / 2.0
        slope = float(np.polyval(np.polyder(center_fit), self._bev_h))
        scaled_slope = slope * (self._m_per_px_x / self._m_per_px_y)
        return float(-math.atan(scaled_slope)), None

    def _heading_pure_pursuit(
        self, fit: LaneFitResult
    ) -> tuple[float, tuple[int, int]]:
        """Pure Pursuit on the centre polynomial.

        BEV convention: y=0 far ahead, y=bev_h near vehicle, x=bev_w/2 centre.

        δ = atan2(2·L·sin(α), L_d)
        """
        center_fit = (fit['left_fit'] + fit['right_fit']) / 2.0
        lookahead_px = self._lookahead_m / self._m_per_px_y
        target_y = float(max(0.0, self._bev_h - lookahead_px))
        target_x = float(np.polyval(center_fit, target_y))
        target_x = float(max(0.0, min(self._bev_w - 1.0, target_x)))

        dx = (target_x - self._bev_w / 2.0) * self._m_per_px_x  # right positive
        dy = (self._bev_h - target_y) * self._m_per_px_y        # forward positive

        L_d = math.sqrt(dx * dx + dy * dy)
        if L_d < 1e-6:
            return 0.0, (self._bev_w // 2, int(target_y))

        alpha = math.atan2(dx, dy)
        delta = math.atan2(2.0 * self._wheelbase_m * math.sin(alpha), L_d)
        return delta, (int(target_x), int(target_y))

    # ── Visualisation ───────────────────────────────────────────────────────

    def _publish_bev(
        self,
        binary_bev: np.ndarray,
        fit: LaneFitResult | None,
        lookahead_pt: tuple[int, int] | None,
    ) -> None:
        bev_bgr = cv2.cvtColor(binary_bev, cv2.COLOR_GRAY2BGR)
        h, w = bev_bgr.shape[:2]

        if fit is not None:
            ploty = fit['ploty']
            left_x = np.polyval(fit['left_fit'], ploty)
            right_x = np.polyval(fit['right_fit'], ploty)
            center_x = (left_x + right_x) / 2.0
            for xs, color in (
                (left_x, (255, 60, 60)),
                (right_x, (60, 60, 255)),
                (center_x, (0, 255, 255)),
            ):
                pts = np.stack((xs, ploty), axis=1).astype(np.int32)
                cv2.polylines(bev_bgr, [pts], isClosed=False, color=color, thickness=3)

        cv2.drawMarker(
            bev_bgr, (w // 2, h - 1), (255, 0, 255),
            cv2.MARKER_TRIANGLE_UP, markerSize=24, thickness=3,
        )

        if lookahead_pt is not None:
            cv2.line(bev_bgr, (w // 2, h - 1), lookahead_pt, (0, 200, 0), 2)
            cv2.drawMarker(
                bev_bgr, lookahead_pt, (0, 255, 0),
                cv2.MARKER_CROSS, markerSize=20, thickness=3,
            )

        if self._show_debug:
            cv2.imshow('E2 BEV CV lane', bev_bgr)
            cv2.waitKey(1)

        try:
            ros_msg = self._bridge.cv2_to_imgmsg(bev_bgr, 'bgr8')
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            self._bev_pub.publish(ros_msg)
        except Exception as exc:
            self.get_logger().warn(f'Could not publish BEV image: {exc}')

    # ── Main callback ────────────────────────────────────────────────────────

    def _image_callback(self, msg: Image) -> None:
        try:
            image: np.ndarray = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            # Publish original image with BEV trapezoid overlaid for calibration check
            if self._bev_src is not None:
                try:
                    roi_img = cv2.resize(image, (_CALIB_W, _CALIB_H)).copy()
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
            mask = self._detect_lane_mask(image)
            try:
                ros_mask = self._bridge.cv2_to_imgmsg(mask, 'mono8')
                ros_mask.header.stamp = msg.header.stamp
                self._mask_pub.publish(ros_mask)
            except Exception:
                pass
            binary_bev = self._bev_warp(mask)
            if binary_bev is None:
                self._valid_pub.publish(Bool(data=False))
                return

            fit = lane_fit(binary_bev)
            if fit is None:
                self._publish_bev(binary_bev, None, None)
                self._valid_pub.publish(Bool(data=False))
                return

            if self._use_pure_pursuit:
                heading, lookahead_pt = self._heading_pure_pursuit(fit)
            else:
                heading, lookahead_pt = self._heading_atan_slope(fit)

            self._publish_bev(binary_bev, fit, lookahead_pt)
            self._heading_pub.publish(Float32(data=float(heading)))
            self._valid_pub.publish(Bool(data=True))

        except Exception as exc:
            self.get_logger().warn(f'CV lane perception error: {exc}')
            self._valid_pub.publish(Bool(data=False))


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = CvLanePerception()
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
