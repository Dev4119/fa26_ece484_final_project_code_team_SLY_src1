from __future__ import annotations

from typing import TypedDict

import numpy as np


class LaneFitResult(TypedDict):
    left_fit: np.ndarray
    right_fit: np.ndarray
    left_fitx: np.ndarray
    right_fitx: np.ndarray
    ploty: np.ndarray


def lane_fit(binary_warped: np.ndarray, nwindows: int = 20, margin: int = 50, minpix: int = 10) -> LaneFitResult | None:
    histogram = np.sum(binary_warped[binary_warped.shape[0] // 2:, :], axis=0)
    midpoint = int(histogram.shape[0] / 2)
    leftx_base = int(np.argmax(histogram[:midpoint]))
    rightx_base = int(np.argmax(histogram[midpoint:]) + midpoint)
    window_height = int(binary_warped.shape[0] / nwindows)

    nonzero = binary_warped.nonzero()
    nonzeroy = np.array(nonzero[0])
    nonzerox = np.array(nonzero[1])
    left_lane_inds = []
    right_lane_inds = []
    left_x_current = leftx_base
    right_x_current = rightx_base
    left_momentum = 0
    right_momentum = 0

    for window in range(nwindows):
        win_y_low = binary_warped.shape[0] - (window + 1) * window_height
        win_y_high = binary_warped.shape[0] - window * window_height

        if right_x_current - left_x_current < margin * 2:
            mid = (left_x_current + right_x_current) / 2.0
            left_x_current = int(mid - margin)
            right_x_current = int(mid + margin)

        good_left_inds = (
            (nonzerox >= left_x_current - margin)
            & (nonzerox <= left_x_current + margin)
            & (nonzeroy >= win_y_low)
            & (nonzeroy <= win_y_high)
        ).nonzero()[0]
        good_right_inds = (
            (nonzerox >= right_x_current - margin)
            & (nonzerox <= right_x_current + margin)
            & (nonzeroy >= win_y_low)
            & (nonzeroy <= win_y_high)
        ).nonzero()[0]

        if len(good_left_inds) > minpix:
            new_x = int(np.mean(nonzerox[good_left_inds]))
            left_momentum = int(0.6 * (new_x - left_x_current) + 0.4 * left_momentum)
            left_x_current = new_x
            left_lane_inds.append(good_left_inds)
        else:
            left_x_current += left_momentum

        if len(good_right_inds) > minpix:
            new_x = int(np.mean(nonzerox[good_right_inds]))
            right_momentum = int(0.6 * (new_x - right_x_current) + 0.4 * right_momentum)
            right_x_current = new_x
            right_lane_inds.append(good_right_inds)
        else:
            right_x_current += right_momentum

    try:
        left_lane_inds = np.concatenate(left_lane_inds)
        right_lane_inds = np.concatenate(right_lane_inds)
    except ValueError:
        return None

    leftx = nonzerox[left_lane_inds]
    lefty = nonzeroy[left_lane_inds]
    rightx = nonzerox[right_lane_inds]
    righty = nonzeroy[right_lane_inds]
    if len(lefty) < 50 or len(righty) < 50:
        return None

    try:
        left_fit = np.polyfit(lefty, leftx, 2)
        right_fit = np.polyfit(righty, rightx, 2)
        ploty = np.linspace(0, binary_warped.shape[0] - 1, binary_warped.shape[0])
        left_fitx = np.polyval(left_fit, ploty)
        right_fitx = np.polyval(right_fit, ploty)
    except Exception:
        return None

    return {
        'left_fit': left_fit,
        'right_fit': right_fit,
        'left_fitx': left_fitx,
        'right_fitx': right_fitx,
        'ploty': ploty,
    }
