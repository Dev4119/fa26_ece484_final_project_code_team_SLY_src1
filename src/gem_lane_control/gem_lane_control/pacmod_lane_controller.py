from __future__ import annotations

from dataclasses import replace
import math
from typing import Any

import rclpy
from rclpy.node import Node

from pacmod2_msgs.msg import GlobalCmd, PositionWithSpeed, SystemCmdFloat, SystemCmdInt, VehicleSpeedRpt
from std_msgs.msg import Bool, Float32

from gem_lane_control.control_math import (
    LaneControllerConfig,
    LaneControllerInput,
    PacmodCommand,
    compute_lane_command,
)
from gem_lane_control.joystick_deadman import JoystickDeadman


class PacmodLaneController(Node):
    def __init__(self):
        super().__init__('pacmod_lane_controller')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('desired_speed_mps', 0.5)
        self.declare_parameter('max_accel', 0.2)
        self.declare_parameter('min_accel', 0.0)
        self.declare_parameter('min_accel_speed_threshold_mps', 0.3)
        self.declare_parameter('max_brake', 0.5)
        self.declare_parameter('safe_brake', 0.35)
        self.declare_parameter('use_brake', True)
        self.declare_parameter('speed_kp', 0.4)
        self.declare_parameter('brake_kp', 0.25)
        self.declare_parameter('active_speed_brake', False)
        self.declare_parameter('overspeed_deadband_mps', 0.3)
        self.declare_parameter('ignore_override', False)
        self.declare_parameter('speed_filter_alpha', 0.35)
        self.declare_parameter('accel_rate_up_per_sec', 0.35)
        self.declare_parameter('accel_rate_down_per_sec', 0.8)
        self.declare_parameter('steering_gain', 0.8)
        self.declare_parameter('steering_sign', 1.0)
        self.declare_parameter('max_front_wheel_angle_deg', 8.0)
        self.declare_parameter('steering_velocity_limit', 1.0)
        self.declare_parameter('stale_lane_timeout_sec', 0.4)
        self.declare_parameter('stale_speed_timeout_sec', 0.5)
        self.declare_parameter('speed_ki', 0.0)
        self.declare_parameter('integral_max', 1.0)
        self.declare_parameter('require_joystick_deadman', True)
        self.declare_parameter('deadman_buttons', [6, 7])
        self.declare_parameter('deadman_latch', False)
        self.declare_parameter('lane_heading_topic', '/gem_lane_control/lane_heading')
        self.declare_parameter('lane_valid_topic', '/gem_lane_control/lane_valid')
        self.declare_parameter('stop_sign_enabled', True)
        self.declare_parameter('stop_sign_distance_topic', '/gem_object_perception/traffic_signs/stop_distance_m')
        self.declare_parameter('stop_sign_detected_topic', '/gem_object_perception/traffic_signs/detected')
        self.declare_parameter('stop_sign_stop_distance_m', 5.0)
        self.declare_parameter('stop_sign_clear_distance_m', 6.5)
        self.declare_parameter('stop_sign_hold_sec', 2.5)
        self.declare_parameter('stop_sign_cooldown_sec', 6.0)
        self.declare_parameter('stop_sign_timeout_sec', 0.75)
        self.declare_parameter('stop_sign_brake', 0.35)

        self._cfg = LaneControllerConfig(
            desired_speed_mps=float(self.get_parameter('desired_speed_mps').value),
            max_accel=float(self.get_parameter('max_accel').value),
            min_accel=float(self.get_parameter('min_accel').value),
            min_accel_speed_threshold_mps=float(self.get_parameter('min_accel_speed_threshold_mps').value),
            max_brake=float(self.get_parameter('max_brake').value),
            safe_brake=float(self.get_parameter('safe_brake').value),
            use_brake=bool(self.get_parameter('use_brake').value),
            speed_kp=float(self.get_parameter('speed_kp').value),
            speed_ki=float(self.get_parameter('speed_ki').value),
            integral_max=float(self.get_parameter('integral_max').value),
            brake_kp=float(self.get_parameter('brake_kp').value),
            active_speed_brake=bool(self.get_parameter('active_speed_brake').value),
            overspeed_deadband_mps=float(self.get_parameter('overspeed_deadband_mps').value),
            steering_gain=float(self.get_parameter('steering_gain').value),
            steering_sign=float(self.get_parameter('steering_sign').value),
            max_front_wheel_angle_deg=float(self.get_parameter('max_front_wheel_angle_deg').value),
            steering_velocity_limit=float(self.get_parameter('steering_velocity_limit').value),
            stale_lane_timeout_sec=float(self.get_parameter('stale_lane_timeout_sec').value),
            stale_speed_timeout_sec=float(self.get_parameter('stale_speed_timeout_sec').value),
        )
        deadman_buttons = tuple(int(button) for button in self.get_parameter('deadman_buttons').value)
        self._deadman = JoystickDeadman(
            bool(self.get_parameter('require_joystick_deadman').value),
            deadman_buttons,
            bool(self.get_parameter('deadman_latch').value),
        )
        if self._deadman.require_deadman and not self._deadman.available:
            self.get_logger().warn(f'Joystick deadman unavailable; vehicle commands stay disabled: {self._deadman.error}')

        self._pacmod_enabled = False
        self._lane_heading: float | None = None
        self._lane_valid = False
        self._lane_stamp: float | None = None
        self._speed: float | None = None
        self._filtered_speed: float | None = None
        self._speed_stamp: float | None = None
        self._last_reason = ''
        self._last_status_log_sec = 0.0
        self._integral_speed: float = 0.0
        self._last_control_sec: float | None = None
        self._ignore_override = bool(self.get_parameter('ignore_override').value)
        self._speed_filter_alpha = float(self.get_parameter('speed_filter_alpha').value)
        self._accel_rate_up_per_sec = float(self.get_parameter('accel_rate_up_per_sec').value)
        self._accel_rate_down_per_sec = float(self.get_parameter('accel_rate_down_per_sec').value)
        self._last_accel_cmd = 0.0
        self._stop_sign_enabled = bool(self.get_parameter('stop_sign_enabled').value)
        self._stop_sign_stop_distance_m = float(self.get_parameter('stop_sign_stop_distance_m').value)
        self._stop_sign_clear_distance_m = float(self.get_parameter('stop_sign_clear_distance_m').value)
        self._stop_sign_hold_sec = float(self.get_parameter('stop_sign_hold_sec').value)
        self._stop_sign_cooldown_sec = float(self.get_parameter('stop_sign_cooldown_sec').value)
        self._stop_sign_timeout_sec = float(self.get_parameter('stop_sign_timeout_sec').value)
        self._stop_sign_brake = float(self.get_parameter('stop_sign_brake').value)
        self._stop_sign_detected: bool | None = None
        self._stop_sign_detected_stamp: float | None = None
        self._stop_sign_distance_m: float | None = None
        self._stop_sign_distance_stamp: float | None = None
        self._stop_sign_state = 'go'
        self._stop_sign_release_sec = 0.0
        self._stop_sign_cooldown_until_sec = 0.0

        self.create_subscription(Float32, str(self.get_parameter('lane_heading_topic').value), self._lane_heading_cb, 10)
        self.create_subscription(Bool, str(self.get_parameter('lane_valid_topic').value), self._lane_valid_cb, 10)
        self.create_subscription(
            Float32,
            str(self.get_parameter('stop_sign_distance_topic').value),
            self._stop_sign_distance_cb,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('stop_sign_detected_topic').value),
            self._stop_sign_detected_cb,
            10,
        )
        self.create_subscription(Bool, '/pacmod/enabled', self._pacmod_enabled_cb, 10)
        self.create_subscription(VehicleSpeedRpt, '/pacmod/vehicle_speed_rpt', self._speed_cb, 10)

        self._global_pub = self.create_publisher(GlobalCmd, '/pacmod/global_cmd', 10)
        self._gear_pub = self.create_publisher(SystemCmdInt, '/pacmod/shift_cmd', 10)
        self._brake_pub = self.create_publisher(SystemCmdFloat, '/pacmod/brake_cmd', 10)
        self._accel_pub = self.create_publisher(SystemCmdFloat, '/pacmod/accel_cmd', 10)
        self._turn_pub = self.create_publisher(SystemCmdInt, '/pacmod/turn_cmd', 10)
        self._steer_pub = self.create_publisher(PositionWithSpeed, '/pacmod/steering_cmd', 10)

        rate_hz = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / rate_hz, self._control_loop)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lane_heading_cb(self, msg: Float32) -> None:
        self._lane_heading = float(msg.data)
        self._lane_stamp = self._now_sec()

    def _lane_valid_cb(self, msg: Bool) -> None:
        self._lane_valid = bool(msg.data)
        self._lane_stamp = self._now_sec()

    def _stop_sign_distance_cb(self, msg: Float32) -> None:
        distance = float(msg.data)
        self._stop_sign_distance_m = distance if math.isfinite(distance) and distance > 0.0 else None
        self._stop_sign_distance_stamp = self._now_sec()

    def _stop_sign_detected_cb(self, msg: Bool) -> None:
        self._stop_sign_detected = bool(msg.data)
        self._stop_sign_detected_stamp = self._now_sec()

    def _pacmod_enabled_cb(self, msg: Bool) -> None:
        self._pacmod_enabled = bool(msg.data)

    def _speed_cb(self, msg: VehicleSpeedRpt) -> None:
        raw_speed = max(0.0, float(msg.vehicle_speed))
        alpha = max(0.0, min(1.0, self._speed_filter_alpha))
        if self._filtered_speed is None:
            self._filtered_speed = raw_speed
        else:
            self._filtered_speed = alpha * raw_speed + (1.0 - alpha) * self._filtered_speed
        self._speed = self._filtered_speed
        self._speed_stamp = self._now_sec()

    def _control_loop(self) -> None:
        now = self._now_sec()
        dt = (now - self._last_control_sec) if self._last_control_sec is not None else (1.0 / 20.0)
        # Clamp dt to guard against long timer gaps that would cause an integral spike.
        dt = min(dt, 0.5)
        self._last_control_sec = now

        command = compute_lane_command(
            LaneControllerInput(
                now_sec=now,
                pacmod_enabled=self._pacmod_enabled,
                deadman_active=self._deadman.active(),
                lane_heading_rad=self._lane_heading,
                lane_valid=self._lane_valid,
                lane_stamp_sec=self._lane_stamp,
                speed_mps=self._speed,
                speed_stamp_sec=self._speed_stamp,
                dt_sec=dt,
                integral_speed=self._integral_speed,
            ),
            self._cfg,
        )
        self._integral_speed = command.integral_speed
        command = self._smooth_accel(command, dt)
        command = self._apply_stop_sign_gate(command, now)
        self._publish_command(command)
        if command.reason != self._last_reason:
            self.get_logger().warn(f'Lane controller state: {command.reason}')
            self._last_reason = command.reason
        if now - self._last_status_log_sec >= 1.0:
            speed_text = 'none' if self._speed is None else f'{self._speed:.2f}'
            stop_text = 'none' if self._stop_sign_distance_m is None else f'{self._stop_sign_distance_m:.1f}'
            self.get_logger().info(
                f'cmd={command.reason} enabled={self._pacmod_enabled} '
                f'deadman={self._deadman.active()} speed={speed_text} '
                f'desired={self._cfg.desired_speed_mps:.2f} '
                f'accel={command.accel:.2f} brake={command.brake:.2f} '
                f'steer={command.steering_wheel_rad:.2f}rad '
                f'stop_sign={stop_text}m state={self._stop_sign_state}'
            )
            self._last_status_log_sec = now

    def _smooth_accel(self, command: PacmodCommand, dt: float) -> PacmodCommand:
        if command.accel <= 0.0 or not command.global_enable:
            smoothed = max(0.0, self._last_accel_cmd - self._accel_rate_down_per_sec * dt)
            if command.reason != 'lane_following':
                smoothed = 0.0
        else:
            delta = command.accel - self._last_accel_cmd
            if delta >= 0.0:
                limit = max(0.0, self._accel_rate_up_per_sec) * dt
                smoothed = self._last_accel_cmd + min(delta, limit)
            else:
                limit = max(0.0, self._accel_rate_down_per_sec) * dt
                smoothed = self._last_accel_cmd + max(delta, -limit)
        self._last_accel_cmd = smoothed
        return replace(command, accel=smoothed)

    def _stop_sign_is_active(self, now: float) -> bool:
        if self._stop_sign_distance_stamp is None or self._stop_sign_distance_m is None:
            return False
        if now - self._stop_sign_distance_stamp > self._stop_sign_timeout_sec:
            return False

        detected_fresh = (
            self._stop_sign_detected_stamp is not None
            and now - self._stop_sign_detected_stamp <= self._stop_sign_timeout_sec
        )
        if detected_fresh and not self._stop_sign_detected:
            return False
        return self._stop_sign_distance_m <= self._stop_sign_stop_distance_m

    def _stop_sign_has_cleared(self, now: float) -> bool:
        if self._stop_sign_distance_stamp is None or now - self._stop_sign_distance_stamp > self._stop_sign_timeout_sec:
            return True
        if self._stop_sign_detected_stamp is not None and now - self._stop_sign_detected_stamp <= self._stop_sign_timeout_sec:
            if not self._stop_sign_detected:
                return True
        if self._stop_sign_distance_m is None:
            return True
        return self._stop_sign_distance_m >= self._stop_sign_clear_distance_m

    def _apply_stop_sign_gate(self, command: PacmodCommand, now: float) -> PacmodCommand:
        if not self._stop_sign_enabled:
            return command
        if not command.global_enable:
            self._stop_sign_state = 'go'
            return command

        if self._stop_sign_state == 'go' and self._stop_sign_is_active(now):
            self._stop_sign_state = 'stopping'
            self._stop_sign_release_sec = now + max(0.0, self._stop_sign_hold_sec)
            self.get_logger().warn(
                f'Stop sign within {self._stop_sign_stop_distance_m:.1f} m; holding for '
                f'{self._stop_sign_hold_sec:.1f} s'
            )

        if self._stop_sign_state == 'stopping':
            if now >= self._stop_sign_release_sec:
                self._stop_sign_state = 'cooldown'
                self._stop_sign_cooldown_until_sec = now + max(0.0, self._stop_sign_cooldown_sec)
            else:
                self._last_accel_cmd = 0.0
                return replace(
                    command,
                    reason='stop_sign_hold',
                    accel=0.0,
                    brake=max(0.0, min(self._cfg.max_brake, self._stop_sign_brake)),
                    integral_speed=0.0,
                )

        if self._stop_sign_state == 'cooldown':
            if self._stop_sign_has_cleared(now) or now >= self._stop_sign_cooldown_until_sec:
                self._stop_sign_state = 'go'
        return command

    def _publish_command(self, command: PacmodCommand) -> None:
        self._global_pub.publish(
            GlobalCmd(
                enable=command.global_enable,
                clear_override=command.clear_override,
                ignore_override=self._ignore_override or command.ignore_override,
            )
        )
        self._gear_pub.publish(SystemCmdInt(command=command.gear_command))
        self._brake_pub.publish(SystemCmdFloat(command=command.brake))
        self._accel_pub.publish(SystemCmdFloat(command=command.accel))
        self._turn_pub.publish(SystemCmdInt(command=command.turn_command))
        self._steer_pub.publish(
            PositionWithSpeed(
                angular_position=command.steering_wheel_rad,
                angular_velocity_limit=command.steering_velocity_limit,
            )
        )


def main(args: Any | None = None) -> None:
    rclpy.init(args=args)
    node = PacmodLaneController()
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
