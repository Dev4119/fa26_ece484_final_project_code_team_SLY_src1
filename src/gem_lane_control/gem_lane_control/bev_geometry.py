from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class IntrinsicsBevConfig:
    camera_height_m: float
    camera_pitch_down_deg: float
    ground_near_m: float
    ground_far_m: float
    ground_width_m: float
    lateral_offset_m: float = 0.0


def ground_rectangle_src_from_intrinsics(
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    config: IntrinsicsBevConfig,
) -> np.ndarray:
    """Project a flat-ground rectangle into a rectified pinhole camera.

    Returned point order matches the legacy bev_config.json order:
    top-right, bottom-right, bottom-left, top-left. Existing callers reorder it
    to OpenCV's top-left, bottom-left, bottom-right, top-right before warping.
    """
    if config.camera_height_m <= 0.0:
        raise ValueError('camera_height_m must be positive')
    if config.ground_far_m <= config.ground_near_m:
        raise ValueError('ground_far_m must be greater than ground_near_m')
    if config.ground_width_m <= 0.0:
        raise ValueError('ground_width_m must be positive')

    half_width = config.ground_width_m / 2.0
    theta = math.radians(config.camera_pitch_down_deg)
    sin_t = math.sin(theta)
    cos_t = math.cos(theta)

    def project(forward_m: float, right_m: float) -> tuple[float, float]:
        x_cam = right_m
        y_cam = -sin_t * forward_m + config.camera_height_m * cos_t
        z_cam = cos_t * forward_m + config.camera_height_m * sin_t
        if z_cam <= 1e-6:
            raise ValueError('ground point projects behind the camera')
        return (
            fx * x_cam / z_cam + cx,
            fy * y_cam / z_cam + cy,
        )

    right = config.lateral_offset_m + half_width
    left = config.lateral_offset_m - half_width
    return np.array(
        [
            project(config.ground_far_m, right),
            project(config.ground_near_m, right),
            project(config.ground_near_m, left),
            project(config.ground_far_m, left),
        ],
        dtype=np.float32,
    )
