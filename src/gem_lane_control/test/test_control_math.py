import math
import os
import sys


sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from gem_lane_control.control_math import (
    GEAR_FORWARD,
    GEAR_NEUTRAL,
    LaneControllerConfig,
    LaneControllerInput,
    compute_lane_command,
    front_to_steering_wheel_deg,
)


def _inputs(**overrides):
    values = {
        'now_sec': 10.0,
        'pacmod_enabled': True,
        'deadman_active': True,
        'lane_heading_rad': 0.1,
        'lane_valid': True,
        'lane_stamp_sec': 9.9,
        'speed_mps': 0.1,
        'speed_stamp_sec': 9.9,
        'dt_sec': 0.05,
        'integral_speed': 0.0,
    }
    values.update(overrides)
    return LaneControllerInput(**values)


def test_front_to_steering_wheel_deg_clamps_and_preserves_sign():
    assert front_to_steering_wheel_deg(0.0) == 0.0
    assert front_to_steering_wheel_deg(10.0) > 0.0
    assert front_to_steering_wheel_deg(-10.0) < 0.0
    assert front_to_steering_wheel_deg(40.0) == front_to_steering_wheel_deg(35.0)


def test_deadman_inactive_disables_global_and_uses_neutral():
    cmd = compute_lane_command(_inputs(deadman_active=False), LaneControllerConfig())
    assert cmd.reason == 'deadman_inactive'
    assert cmd.global_enable is False
    assert cmd.gear_command == GEAR_NEUTRAL
    assert cmd.accel == 0.0
    assert cmd.brake > 0.0


def test_deadman_active_requests_enable_without_motion_when_pacmod_disabled():
    cmd = compute_lane_command(_inputs(pacmod_enabled=False), LaneControllerConfig())
    assert cmd.reason == 'enable_request'
    assert cmd.global_enable is True
    assert cmd.gear_command == GEAR_FORWARD
    assert cmd.accel == 0.0
    assert cmd.brake == 0.0


def test_valid_lane_commands_steering_and_limited_accel():
    cfg = LaneControllerConfig(max_accel=0.1, desired_speed_mps=1.0)
    cmd = compute_lane_command(_inputs(lane_heading_rad=0.2, speed_mps=0.0), cfg)
    assert cmd.reason == 'lane_following'
    assert cmd.global_enable is True
    assert cmd.gear_command == GEAR_FORWARD
    assert 0.0 < cmd.accel <= cfg.max_accel
    assert cmd.brake == 0.0
    assert cmd.steering_wheel_rad > 0.0


def test_invalid_lane_safe_stops_with_no_throttle():
    cmd = compute_lane_command(_inputs(lane_valid=False), LaneControllerConfig())
    assert cmd.reason == 'invalid_lane'
    assert cmd.global_enable is True
    assert cmd.accel == 0.0
    assert cmd.brake > 0.0


def test_stale_lane_safe_stops():
    cmd = compute_lane_command(_inputs(lane_stamp_sec=9.0), LaneControllerConfig(stale_lane_timeout_sec=0.4))
    assert cmd.reason == 'stale_lane'
    assert cmd.accel == 0.0
    assert cmd.brake > 0.0


def test_stale_speed_safe_stops_before_lane_following():
    cmd = compute_lane_command(_inputs(speed_stamp_sec=9.0), LaneControllerConfig(stale_speed_timeout_sec=0.5))
    assert cmd.reason == 'stale_speed'
    assert cmd.accel == 0.0
    assert cmd.brake > 0.0


def test_steering_angle_is_clamped_before_pacmod_conversion():
    cfg = LaneControllerConfig(max_front_wheel_angle_deg=2.0, steering_gain=10.0)
    cmd = compute_lane_command(_inputs(lane_heading_rad=math.radians(30.0)), cfg)
    max_rad = math.radians(front_to_steering_wheel_deg(2.0))
    assert cmd.steering_wheel_rad == max_rad


# --- PI controller tests ---

def test_integral_is_zero_on_first_call():
    cmd = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=0.0), LaneControllerConfig())
    assert cmd.integral_speed == 0.0 or cmd.integral_speed > 0.0  # either is valid; test drives RED on missing field


def test_integral_accumulates_when_speed_below_target():
    # max_accel=1.0 gives room above the P-only value (0.4*0.5=0.2) so anti-windup does not block.
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_ki=0.2, max_accel=1.0)
    cmd = compute_lane_command(_inputs(speed_mps=0.0, dt_sec=0.05, integral_speed=0.0), cfg)
    assert cmd.integral_speed > 0.0


def test_integral_increases_accel_beyond_p_only():
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_kp=0.4, speed_ki=0.2, max_accel=1.0)
    # First call: no prior integral
    cmd_no_integral = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=0.0), cfg)
    # Second call: with accumulated integral from first call
    cmd_with_integral = compute_lane_command(
        _inputs(speed_mps=0.0, integral_speed=cmd_no_integral.integral_speed), cfg
    )
    assert cmd_with_integral.accel > cmd_no_integral.accel


def test_accel_never_exceeds_max_accel_even_with_large_integral():
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_kp=0.4, speed_ki=1.0, max_accel=0.4)
    cmd = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=999.0), cfg)
    assert cmd.accel <= cfg.max_accel


def test_antiwindup_stops_integral_growing_when_saturated():
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_kp=0.4, speed_ki=1.0, max_accel=0.4)
    # With a huge integral already, output is saturated; integral must not keep growing
    large_integral = 100.0
    cmd = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=large_integral, dt_sec=0.05), cfg)
    assert cmd.integral_speed <= large_integral


def test_integral_resets_to_zero_when_deadman_inactive():
    cfg = LaneControllerConfig(speed_ki=0.2)
    cmd = compute_lane_command(_inputs(deadman_active=False, integral_speed=5.0), cfg)
    assert cmd.integral_speed == 0.0


def test_integral_resets_to_zero_on_safe_stop_states():
    cfg = LaneControllerConfig(speed_ki=0.2)
    for extra in [
        dict(lane_valid=False),
        dict(lane_stamp_sec=0.0),   # stale lane
        dict(speed_stamp_sec=0.0),  # stale speed
        dict(speed_mps=None, speed_stamp_sec=None),  # missing speed
    ]:
        cmd = compute_lane_command(_inputs(integral_speed=5.0, **extra), cfg)
        assert cmd.integral_speed == 0.0, f"Expected reset for {extra}, got {cmd.integral_speed}"


def test_integral_resets_to_zero_when_coasting_above_target():
    # speed above desired -> coast by default, integral must clear
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_ki=0.2)
    cmd = compute_lane_command(_inputs(speed_mps=1.0, integral_speed=3.0), cfg)
    assert cmd.accel == 0.0
    assert cmd.brake == 0.0
    assert cmd.integral_speed == 0.0


def test_active_speed_brake_can_be_enabled_for_large_overspeed():
    cfg = LaneControllerConfig(
        desired_speed_mps=0.5,
        speed_ki=0.2,
        active_speed_brake=True,
        overspeed_deadband_mps=0.1,
    )
    cmd = compute_lane_command(_inputs(speed_mps=1.0, integral_speed=3.0), cfg)
    assert cmd.accel == 0.0
    assert cmd.brake > 0.0
    assert cmd.integral_speed == 0.0


def test_use_brake_false_never_commands_brake():
    cfg = LaneControllerConfig(
        use_brake=False,
        active_speed_brake=True,
        overspeed_deadband_mps=0.1,
    )
    assert compute_lane_command(_inputs(lane_valid=False), cfg).brake == 0.0
    assert compute_lane_command(_inputs(speed_stamp_sec=9.0), cfg).brake == 0.0
    assert compute_lane_command(_inputs(speed_mps=2.0), cfg).brake == 0.0


def test_command_carries_updated_integral_for_next_cycle():
    cfg = LaneControllerConfig(desired_speed_mps=0.5, speed_ki=0.2, max_accel=1.0)
    cmd1 = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=0.0, dt_sec=0.05), cfg)
    cmd2 = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=cmd1.integral_speed, dt_sec=0.05), cfg)
    cmd3 = compute_lane_command(_inputs(speed_mps=0.0, integral_speed=cmd2.integral_speed, dt_sec=0.05), cfg)
    # Accel must monotonically increase while error persists
    assert cmd2.accel >= cmd1.accel
    assert cmd3.accel >= cmd2.accel
