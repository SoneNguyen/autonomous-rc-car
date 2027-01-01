"""Tests for AI + CV lane midpoint detection, horizontal-line filtering, crosswalks, and intersections."""

from __future__ import annotations

from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from car_decision.lane_follower import LaneFollowerController, target_drive  # noqa: E402
from car_decision.lane_model import LaneModel, detect_lane_geometry  # noqa: E402


def _intent(behavior="FOLLOW_ROUTE", **overrides):
    return {
        "behavior": behavior,
        "preferred_side": "none",
        "class_margin_m": 0.1125,
        "speed_cap_mps": 0.35,
        "valid_until_ns": 5_000_000_000,
        **overrides,
    }


def _make_lane_image(*, shift_px: int = 0, left_present: bool = True, right_present: bool = True,
                     horizontal_bar: bool = False, crosswalk: bool = False) -> np.ndarray:
    """Create a synthetic 160x120 BGR road image with white lane lines on dark asphalt."""
    img = np.full((120, 160, 3), 40, dtype=np.uint8)
    for r in range(50):
        y = 70 + r
        half_w = int(0.5 * (1.56 * (10.5 + r)))
        cx = 80 + shift_px
        if left_present:
            lx = max(2, min(157, cx - half_w))
            cv2.line(img, (lx - 2, y), (lx + 2, y), (235, 235, 235), 1)
        if right_present:
            rx = max(2, min(157, cx + half_w))
            cv2.line(img, (rx - 2, y), (rx + 2, y), (235, 235, 235), 1)
    if horizontal_bar:
        # Solid stop line across the lane.
        cv2.rectangle(img, (25, 92), (135, 95), (235, 235, 235), -1)
    if crosswalk:
        # Zebra stripes across the lane.
        for x0 in range(30, 130, 16):
            cv2.rectangle(img, (x0, 88), (x0 + 7, 102), (235, 235, 235), -1)
    return img


def test_midpoint_detection_tracks_centered_and_shifted_lanes():
    centered = detect_lane_geometry(_make_lane_image(shift_px=0))
    shifted_left = detect_lane_geometry(_make_lane_image(shift_px=-20))
    shifted_right = detect_lane_geometry(_make_lane_image(shift_px=20))

    assert centered["detected"] is True
    assert -0.15 < centered["midpoint_offset_norm"] < 0.0
    assert shifted_left["midpoint_offset_norm"] > 0.15
    assert shifted_right["midpoint_offset_norm"] < -0.15


def test_horizontal_stop_line_does_not_corrupt_lane_midpoint():
    clean = detect_lane_geometry(_make_lane_image(shift_px=0))
    with_bar = detect_lane_geometry(_make_lane_image(shift_px=0, horizontal_bar=True))

    assert with_bar["detected"] is True
    assert with_bar["horizontal_line_detected"] is True
    assert with_bar["crosswalk_detected"] is False
    assert abs(with_bar["midpoint_offset_norm"] - clean["midpoint_offset_norm"]) < 0.05


def test_crosswalk_is_detected_and_reduces_speed_while_keeping_lane_center():
    img = _make_lane_image(shift_px=0, crosswalk=True)
    geom = detect_lane_geometry(img)
    assert geom["crosswalk_detected"] is True
    assert geom["detected"] is True

    normal = target_drive(
        lane=detect_lane_geometry(_make_lane_image(shift_px=0)),
        intent=_intent(), entry_speed_mps=0.35, now_ns=1_000_000_000,
    )
    slowed = target_drive(
        lane=geom, intent=_intent(), entry_speed_mps=0.35, now_ns=1_000_000_000,
    )
    assert slowed["speed_mps"] < normal["speed_mps"]
    assert slowed["speed_mps"] > 0.0


def test_single_visible_line_still_estimates_lane_midpoint():
    right_only = detect_lane_geometry(_make_lane_image(shift_px=0, left_present=False, right_present=True))
    left_only = detect_lane_geometry(_make_lane_image(shift_px=0, left_present=True, right_present=False))
    assert right_only["detected"] is True
    assert left_only["detected"] is True
    assert abs(right_only["midpoint_offset_norm"]) < 0.12
    assert abs(left_only["midpoint_offset_norm"]) < 0.12


def test_two_lanes_visible_always_sticks_to_right_lane():
    # Three lines visible: oncoming left edge, center divider, and right outer edge.
    img = np.full((120, 160, 3), 40, dtype=np.uint8)
    for r in range(50):
        y = 70 + r
        w = int(2.0 * (10.5 + r))  # lane width in pixels
        center_div = 82  # even when divider is slightly right of image center
        left_outer = max(2, center_div - w)
        right_outer = min(157, center_div + w)
        for lx in (left_outer, center_div, right_outer):
            cv2.line(img, (lx - 1, y), (lx + 1, y), (235, 235, 235), 1)
    geom = detect_lane_geometry(img)
    assert geom["detected"] is True
    # Rightmost lane midpoint is > 82 (to the right of the center divider).
    assert geom["midpoint_x_px"] > 85.0
    assert geom["midpoint_offset_norm"] < -0.05


def test_trained_lane_model_analyzes_crosswalk_and_intersections():
    model_dir = Path(__file__).resolve().parents[4] / "artifacts/obstacle-course/lane-model"
    if not (model_dir / "shape.xml.gz").is_file():
        pytest.skip("trained lane model artifacts not present")
    model = LaneModel(model_dir)
    result = model.analyze(_make_lane_image(shift_px=-15, crosswalk=True))
    assert result["detected"] is True
    assert result["crosswalk_detected"] is True
    assert result["marking"] == "crosswalk"
    assert result["midpoint_offset_norm"] > 0.1
