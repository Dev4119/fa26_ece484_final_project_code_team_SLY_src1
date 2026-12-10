#!/usr/bin/env python3
"""GNSS waypoint Pure Pursuit node.

Loads (lon, lat, heading) CSV waypoints, computes Pure Pursuit front-wheel
angle from live GPS/INS, and publishes lane_heading + lane_valid so that
pacmod_lane_controller handles all vehicle commands unchanged.
"""
from __future__ import annotations

import csv
import math
from typing import Any

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import NavSatFix
from septentrio_gnss_driver.msg import INSNavGeod
from std_msgs.msg import Bool, Float32, Int32
from visualization_msgs.msg import Marker

_R = 6_371_000.0  # earth radius [m]


def _haversine(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin(math.radians(lat2 - lat1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return _R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def _angle_diff_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


class GnssPurePursuit(Node):
    def __init__(self) -> None:
        super().__init__('gnss_pure_pursuit')

        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('lookahead_m', 3.0)
        self.declare_parameter('wheelbase_m', 1.75)
        self.declare_parameter('loop', True)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('lane_heading_topic', '/gem_lane_control/lane_heading')
        self.declare_parameter('lane_valid_topic', '/gem_lane_control/lane_valid')
        self.declare_parameter('target_marker_topic', '/gem_lane_control/target_waypoint_marker')
        self.declare_parameter('target_index_topic', '/gem_lane_control/target_waypoint_idx')
        self.declare_parameter('target_marker_frame', 'base_link')
        self.declare_parameter('target_marker_z_m', 0.6)
        self.declare_parameter('use_waypoint_heading', True)
        self.declare_parameter('max_waypoint_heading_error_deg', 110.0)
        self.declare_parameter('min_closest_forward_m', -1.0)
        self.declare_parameter('min_target_forward_m', 0.5)

        self._lookahead_m = float(self.get_parameter('lookahead_m').value)
        self._wheelbase_m = float(self.get_parameter('wheelbase_m').value)
        self._loop = bool(self.get_parameter('loop').value)
        self._use_waypoint_heading = bool(self.get_parameter('use_waypoint_heading').value)
        self._max_waypoint_heading_error_deg = float(
            self.get_parameter('max_waypoint_heading_error_deg').value
        )
        self._min_closest_forward_m = float(self.get_parameter('min_closest_forward_m').value)
        self._min_target_forward_m = float(self.get_parameter('min_target_forward_m').value)

        self._waypoints: list[tuple[float, float]] = []  # (lat, lon)
        self._waypoint_headings_deg: list[float | None] = []
        self._segment_lengths_m: list[float] = []

        waypoint_file = str(self.get_parameter('waypoint_file').value)
        self._load_waypoints(waypoint_file)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._lat: float | None = None
        self._lon: float | None = None
        self._heading: float | None = None  # INS heading: North=0, CW positive [deg]
        self._closest_idx = 0

        heading_topic = str(self.get_parameter('lane_heading_topic').value)
        valid_topic = str(self.get_parameter('lane_valid_topic').value)
        marker_topic = str(self.get_parameter('target_marker_topic').value)
        index_topic = str(self.get_parameter('target_index_topic').value)
        self._target_marker_frame = str(self.get_parameter('target_marker_frame').value)
        self._target_marker_z_m = float(self.get_parameter('target_marker_z_m').value)
        self._heading_pub = self.create_publisher(Float32, heading_topic, 10)
        self._valid_pub = self.create_publisher(Bool, valid_topic, 10)
        self._target_marker_pub = self.create_publisher(Marker, marker_topic, 10)
        self._target_index_pub = self.create_publisher(Int32, index_topic, 10)

        self.create_subscription(NavSatFix, '/navsatfix', self._gnss_cb, 10)
        self.create_subscription(INSNavGeod, '/insnavgeod', self._ins_cb, 10)

        rate = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / rate, self._control_loop)

    def _compute_segment_lengths(self) -> list[float]:
        n = len(self._waypoints)
        if n < 2:
            return []

        lengths: list[float] = []
        for i, (lat, lon) in enumerate(self._waypoints):
            if i == n - 1 and not self._loop:
                lengths.append(0.0)
                continue
            next_lat, next_lon = self._waypoints[(i + 1) % n]
            lengths.append(_haversine(lat, lon, next_lat, next_lon))
        return lengths

    def _gnss_cb(self, msg: NavSatFix) -> None:
        self._lat = msg.latitude
        self._lon = msg.longitude

    def _ins_cb(self, msg: INSNavGeod) -> None:
        self._heading = msg.heading

    def _enu_delta(self, lat: float, lon: float, target_lat: float, target_lon: float) -> tuple[float, float]:
        cos_lat = math.cos(math.radians(lat))
        dx = (target_lon - lon) * cos_lat * math.radians(1) * _R  # east +
        dy = (target_lat - lat) * math.radians(1) * _R            # north +
        return dx, dy

    def _vehicle_frame(self, dx: float, dy: float, heading_deg: float) -> tuple[float, float]:
        heading_rad = math.radians(heading_deg)
        x_forward = dx * math.sin(heading_rad) + dy * math.cos(heading_rad)
        y_left = -dx * math.cos(heading_rad) + dy * math.sin(heading_rad)
        return x_forward, y_left

    def _waypoint_heading_matches(self, idx: int, heading_deg: float) -> bool:
        if not self._use_waypoint_heading:
            return True
        wp_heading = self._waypoint_headings_deg[idx]
        if wp_heading is None:
            return True
        return _angle_diff_deg(wp_heading, heading_deg) <= self._max_waypoint_heading_error_deg

    def _find_closest(self, lat: float, lon: float, heading_deg: float) -> int:
        n = len(self._waypoints)
        best, best_d = None, float('inf')
        fallback, fallback_d = 0, float('inf')
        for idx in range(n):
            wp_lat, wp_lon = self._waypoints[idx]
            dx, dy = self._enu_delta(lat, lon, wp_lat, wp_lon)
            x_forward, _ = self._vehicle_frame(dx, dy, heading_deg)
            d = math.hypot(dx, dy)

            if d < fallback_d:
                fallback_d = d
                fallback = idx
            if x_forward < self._min_closest_forward_m:
                continue
            if not self._waypoint_heading_matches(idx, heading_deg):
                continue
            if d < best_d:
                best_d = d
                best = idx

        return fallback if best is None else best

    def _find_lookahead(self, lat: float, lon: float, heading_deg: float, from_idx: int) -> tuple[int, float, float] | None:
        n = len(self._waypoints)
        if n == 0 or not self._segment_lengths_m:
            return None

        distance_along_path = 0.0
        max_steps = n if self._loop else max(0, n - from_idx - 1)
        idx = from_idx

        for _ in range(max_steps):
            if not self._loop and idx >= n - 1:
                break

            distance_along_path += self._segment_lengths_m[idx]
            idx = (idx + 1) % n

            if distance_along_path >= self._lookahead_m:
                wp_lat, wp_lon = self._waypoints[idx]
                dx, dy = self._enu_delta(lat, lon, wp_lat, wp_lon)
                x_forward, _ = self._vehicle_frame(dx, dy, heading_deg)
                if x_forward < self._min_target_forward_m:
                    continue
                if not self._waypoint_heading_matches(idx, heading_deg):
                    continue
                return idx, wp_lat, wp_lon
        return None

    def _clear_target_marker(self) -> None:
        marker = Marker()
        marker.header.frame_id = self._target_marker_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'gnss_pure_pursuit_target'
        marker.action = Marker.DELETEALL
        self._target_marker_pub.publish(marker)

    def _publish_target_marker(
        self,
        target_idx: int,
        x_forward: float,
        y_left: float,
        distance_m: float,
    ) -> None:
        stamp = self.get_clock().now().to_msg()

        sphere = Marker()
        sphere.header.frame_id = self._target_marker_frame
        sphere.header.stamp = stamp
        sphere.ns = 'gnss_pure_pursuit_target'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = x_forward
        sphere.pose.position.y = y_left
        sphere.pose.position.z = self._target_marker_z_m
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 0.65
        sphere.scale.y = 0.65
        sphere.scale.z = 0.65
        sphere.color.r = 1.0
        sphere.color.g = 0.55
        sphere.color.b = 0.05
        sphere.color.a = 1.0
        sphere.lifetime.sec = 1

        label = Marker()
        label.header.frame_id = self._target_marker_frame
        label.header.stamp = stamp
        label.ns = 'gnss_pure_pursuit_target'
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x_forward
        label.pose.position.y = y_left
        label.pose.position.z = self._target_marker_z_m + 0.8
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0
        label.text = f'WP {target_idx}\n{distance_m:.1f} m'
        label.lifetime.sec = 1

        self._target_marker_pub.publish(sphere)
        self._target_marker_pub.publish(label)
        self._target_index_pub.publish(Int32(data=target_idx))

    def _control_loop(self) -> None:
        if self._lat is None or self._lon is None or self._heading is None:
            self._valid_pub.publish(Bool(data=False))
            self._clear_target_marker()
            return
        if not self._waypoints:
            self._valid_pub.publish(Bool(data=False))
            self._clear_target_marker()
            return

        self._closest_idx = self._find_closest(self._lat, self._lon, self._heading)
        lookahead = self._find_lookahead(self._lat, self._lon, self._heading, self._closest_idx)
        if lookahead is None:
            self._valid_pub.publish(Bool(data=False))
            self._clear_target_marker()
            return

        target_idx, target_lat, target_lon = lookahead

        # ENU displacement to lookahead [m]
        dx, dy = self._enu_delta(self._lat, self._lon, target_lat, target_lon)

        L_d = math.sqrt(dx * dx + dy * dy)
        if L_d < 0.1:
            self._valid_pub.publish(Bool(data=False))
            return

        x_forward, y_left = self._vehicle_frame(dx, dy, self._heading)
        alpha = math.atan2(y_left, x_forward)  # left is positive

        delta = math.atan2(2.0 * self._wheelbase_m * math.sin(alpha), L_d)

        self._heading_pub.publish(Float32(data=float(delta)))
        self._valid_pub.publish(Bool(data=True))
        self._publish_target_marker(target_idx, x_forward, y_left, L_d)
        self.get_logger().debug(
            f'closest_wp={self._closest_idx}/{len(self._waypoints)} target_wp={target_idx} '
            f'forward={x_forward:.1f}m alpha={math.degrees(alpha):.1f}° '
            f'delta={math.degrees(delta):.1f}°'
        )


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = GnssPurePursuit()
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
