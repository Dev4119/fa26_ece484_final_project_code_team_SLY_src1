import os
import sys

import numpy as np
import pytest


sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from gem_lane_control.bev_geometry import IntrinsicsBevConfig, ground_rectangle_src_from_intrinsics


def test_ground_rectangle_projection_is_symmetric_and_legacy_ordered():
    cfg = IntrinsicsBevConfig(
        camera_height_m=1.2,
        camera_pitch_down_deg=5.0,
        ground_near_m=1.5,
        ground_far_m=8.0,
        ground_width_m=3.2,
    )
    src = ground_rectangle_src_from_intrinsics(
        fx=263.7889709472656,
        fy=263.7889709472656,
        cx=308.12298583984375,
        cy=179.60777282714844,
        config=cfg,
    )

    top_right, bottom_right, bottom_left, top_left = src
    assert top_right[0] > top_left[0]
    assert bottom_right[0] > bottom_left[0]
    assert bottom_right[1] > top_right[1]
    assert bottom_left[1] > top_left[1]
    assert np.isclose(top_right[1], top_left[1])
    assert np.isclose(bottom_right[1], bottom_left[1])


def test_ground_rectangle_rejects_bad_dimensions():
    cfg = IntrinsicsBevConfig(
        camera_height_m=1.2,
        camera_pitch_down_deg=5.0,
        ground_near_m=8.0,
        ground_far_m=1.5,
        ground_width_m=3.2,
    )
    with pytest.raises(ValueError):
        ground_rectangle_src_from_intrinsics(260.0, 260.0, 320.0, 180.0, cfg)
