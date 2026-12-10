from __future__ import annotations

from dataclasses import dataclass
import math


GEAR_NEUTRAL = 2
GEAR_FORWARD = 3
TURN_NONE = 1


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def front_to_steering_wheel_deg(front_angle_deg: float) -> float:
    """Convert GEM front-wheel angle in degrees to PACMod steering wheel degrees."""
    front_angle_deg = clamp(front_angle_deg, -35.0, 35.0)
    angle = abs(front_angle_deg)
    steering = -0.1084 * angle ** 2 + 21.775 * angle
    return round(steering if front_angle_deg >= 0.0 else -steering, 2)


@dataclass(frozen=True)
class LaneControllerConfig:
    desired_speed_mps: float = 0.5
    max_accel: float = 0.2
    min_accel: float = 0.0
    min_accel_speed_threshold_mps: float = 0.3
    max_brake: float = 0.5
    safe_brake: float = 0.35
    use_brake: bool = True
    speed_kp: float = 0.4
    speed_ki: float = 0.0
    integral_max: float = 1.0
    brake_kp: float = 0.25
    active_speed_brake: bool = False
    overspeed_deadband_mps: float = 0.3
    steering_gain: float = 0.8
    steering_sign: float = 1.0
    max_front_wheel_angle_deg: float = 8.0
    steering_velocity_limit: float = 1.0
    stale_lane_timeout_sec: float = 0.4
    stale_speed_timeout_sec: float = 0.5


@dataclass(frozen=True)
class LaneControllerInput:
    now_sec: float
    pacmod_enabled: bool
    deadman_active: bool
    lane_heading_rad: float | None
    lane_valid: bool
    lane_stamp_sec: float | None
    speed_mps: float | None
    speed_stamp_sec: float | None
    dt_sec: float = 0.05
    integral_speed: float = 0.0


@dataclass(frozen=True)
class PacmodCommand:
    reason: str
    global_enable: bool
    clear_override: bool
    ignore_override: bool
    gear_command: int
    brake: float
    accel: float
    turn_command: int
    steering_wheel_rad: float
    steering_velocity_limit: float
    integral_speed: float = 0.0

    @property
    def moving(self) -> bool:
        return self.accel > 0.0 and self.brake == 0.0


def _safe_stop(reason: str, cfg: LaneControllerConfig, global_enable: bool) -> PacmodCommand:
    return PacmodCommand(
        reason=reason,
        global_enable=global_enable,
        clear_override=True,
        ignore_override=False,
        gear_command=GEAR_FORWARD if global_enable else GEAR_NEUTRAL,
        brake=clamp(cfg.safe_brake, 0.0, cfg.max_brake) if cfg.use_brake else 0.0,
        accel=0.0,
        turn_command=TURN_NONE,
        steering_wheel_rad=0.0,
        steering_velocity_limit=cfg.steering_velocity_limit,
    )


def compute_lane_command(inputs: LaneControllerInput, cfg: LaneControllerConfig) -> PacmodCommand:
    if not inputs.deadman_active:
        return _safe_stop('deadman_inactive', cfg, global_enable=False)

    if not inputs.pacmod_enabled:
        return PacmodCommand(
            reason='enable_request',
            global_enable=True,
            clear_override=True,
            ignore_override=False,
            gear_command=GEAR_FORWARD,
            brake=0.0,
            accel=0.0,
            turn_command=TURN_NONE,
            steering_wheel_rad=0.0,
            steering_velocity_limit=cfg.steering_velocity_limit,
            integral_speed=0.0,
        )

    if inputs.speed_mps is None or inputs.speed_stamp_sec is None:
        return _safe_stop('missing_speed', cfg, global_enable=True)

    if inputs.now_sec - inputs.speed_stamp_sec > cfg.stale_speed_timeout_sec:
        return _safe_stop('stale_speed', cfg, global_enable=True)

    if inputs.lane_heading_rad is None or inputs.lane_stamp_sec is None:
        return _safe_stop('missing_lane', cfg, global_enable=True)

    if not inputs.lane_valid:
        return _safe_stop('invalid_lane', cfg, global_enable=True)

    if inputs.now_sec - inputs.lane_stamp_sec > cfg.stale_lane_timeout_sec:
        return _safe_stop('stale_lane', cfg, global_enable=True)

    front_angle = math.degrees(inputs.lane_heading_rad) * cfg.steering_gain * cfg.steering_sign
    front_angle = clamp(front_angle, -cfg.max_front_wheel_angle_deg, cfg.max_front_wheel_angle_deg)
    steering_wheel_rad = math.radians(front_to_steering_wheel_deg(front_angle))

    speed_error = cfg.desired_speed_mps - max(0.0, inputs.speed_mps)
    if speed_error >= 0.0:
        # Conditional-integration anti-windup: hold integral when saturated and error
        # would push further into saturation.
        p_only = cfg.speed_kp * speed_error + cfg.speed_ki * inputs.integral_speed
        saturated_high = p_only >= cfg.max_accel and speed_error > 0.0
        if saturated_high:
            new_integral = inputs.integral_speed
        else:
            new_integral = clamp(
                inputs.integral_speed + speed_error * inputs.dt_sec,
                0.0,
                cfg.integral_max,
            )
        accel = clamp(cfg.speed_kp * speed_error + cfg.speed_ki * new_integral, 0.0, cfg.max_accel)
        if accel > 0.0 and inputs.speed_mps < cfg.min_accel_speed_threshold_mps:
            accel = max(accel, clamp(cfg.min_accel, 0.0, cfg.max_accel))
        brake = 0.0
    elif abs(speed_error) <= cfg.overspeed_deadband_mps or not cfg.active_speed_brake:
        new_integral = 0.0
        accel = 0.0
        brake = 0.0
    else:
        new_integral = 0.0
        accel = 0.0
        brake = clamp(cfg.brake_kp * abs(speed_error), 0.0, cfg.max_brake) if cfg.use_brake else 0.0

    return PacmodCommand(
        reason='lane_following',
        global_enable=True,
        clear_override=True,
        ignore_override=False,
        gear_command=GEAR_FORWARD,
        brake=brake,
        accel=accel,
        turn_command=TURN_NONE,
        steering_wheel_rad=steering_wheel_rad,
        steering_velocity_limit=cfg.steering_velocity_limit,
        integral_speed=new_integral,
    )
