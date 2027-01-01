"""POV lane-midpoint steering, avoidance bias, and command freshness tests."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))
from car_decision.controller_request_adapter import bounded_drive_target  # noqa: E402
from car_decision.planner_intent_adapter import target_drive  # noqa: E402


def _intent(behavior="FOLLOW_ROUTE", **overrides):
    return {
        "behavior": behavior,
        "preferred_side": "none",
        "class_margin_m": 0.1125,
        "speed_cap_mps": 0.35,
        "valid_until_ns": 5_000_000_000,
        **overrides,
    }


def _lane(offset=0.0, heading=0.0, **overrides):
    return {
        "shape": "straight",
        "marking": "dashed",
        "detected": True,
        "midpoint_offset_norm": offset,
        "heading_error_rad": heading,
        "confidence": 1.0,
        "crosswalk_detected": False,
        **overrides,
    }


def test_centered_lane_holds_zero_steering_and_offsets_steer_toward_midpoint():
    centered = target_drive(lane=_lane(0.0), intent=_intent(), entry_speed_mps=0.35, now_ns=1_000_000_000)
    left_mid = target_drive(lane=_lane(0.3), intent=_intent(), entry_speed_mps=0.35, now_ns=1_000_000_000)
    right_mid = target_drive(lane=_lane(-0.3), intent=_intent(), entry_speed_mps=0.35, now_ns=1_000_000_000)

    assert centered["speed_mps"] == pytest.approx(0.35)
    assert centered["steering_angle_rad"] == pytest.approx(0.0, abs=1e-9)
    assert left_mid["steering_angle_rad"] > 0.0
    assert right_mid["steering_angle_rad"] < 0.0


def test_avoidance_intent_biases_steering_to_configured_side_and_applies_speed_cap():
    left = target_drive(
        lane=_lane(0.0),
        intent=_intent("AVOID_LEFT", preferred_side="left", speed_cap_mps=0.2),
        entry_speed_mps=0.35,
        now_ns=1_000_000_000,
    )
    right = target_drive(
        lane=_lane(0.0),
        intent=_intent("AVOID_RIGHT", preferred_side="right", speed_cap_mps=0.2),
        entry_speed_mps=0.35,
        now_ns=1_000_000_000,
    )
    assert left["steering_angle_rad"] > 0.0
    assert right["steering_angle_rad"] < 0.0
    assert left["speed_mps"] <= 0.2
    assert right["speed_mps"] <= 0.2


@pytest.mark.parametrize("behavior", ["STOP"])
def test_stop_or_expired_intent_fails_closed(behavior):
    command = target_drive(
        lane=_lane(0.2), intent=_intent(behavior), entry_speed_mps=0.35, now_ns=1_000_000_000,
    )
    assert command == {"speed_mps": 0.0, "steering_angle_rad": 0.0}
    expired = target_drive(
        lane=_lane(0.2), intent=_intent(valid_until_ns=999), entry_speed_mps=0.35, now_ns=1_000,
    )
    assert expired["speed_mps"] == 0.0


def test_target_bounds_are_enforced():
    assert bounded_drive_target(
        {"speed_mps": 5.0, "steering_angle_rad": 3.0, "valid_until_ns": 10},
        max_speed_mps=1.0, max_steering_angle_rad=0.45, now_ns=9,
    ) == pytest.approx((1.0, 0.45))
    assert bounded_drive_target(
        {"speed_mps": 5.0, "steering_angle_rad": 3.0, "valid_until_ns": 8},
        max_speed_mps=1.0, max_steering_angle_rad=0.45, now_ns=9,
    ) == (0.0, 0.0)
    with pytest.raises(ValueError, match="finite"):
        bounded_drive_target(
            {"speed_mps": float("nan"), "steering_angle_rad": 0.0, "valid_until_ns": 10},
            max_speed_mps=1.0, max_steering_angle_rad=0.45, now_ns=9,
        )
