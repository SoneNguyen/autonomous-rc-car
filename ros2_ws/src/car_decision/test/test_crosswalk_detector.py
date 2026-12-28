"""Unit tests for front-camera white crosswalk detection and decision-engine yield."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(PACKAGE_ROOT))

from car_decision.crosswalk_detector import CrosswalkDetector
from car_decision.decision_engine import DecisionEngine


CONFIG_ROOT = REPO / "ros2_ws/src/car_bringup/config/obstacle_course"


def _render_synthetic_camera(
    *,
    width: int = 640,
    height: int = 480,
    hfov: float = 1.2217304764,
    cam_h: float = 0.10,
    crosswalk_x_m: float | None = None,
    stop_line_only_x_m: float | None = None,
    parking_dashes: bool = False,
) -> np.ndarray:
    """Render a pinhole road scene matching model.sdf's front_camera."""
    focal = (width / 2.0) / math.tan(hfov / 2.0)
    img = np.full((height, width, 3), (28, 28, 28), dtype=np.uint8)
    # Sky above horizon.
    img[: height // 2, :] = (210, 195, 175)

    def proj(x_fwd: float, y_left: float) -> tuple[int, int]:
        u = int(round(width / 2.0 - focal * (y_left / x_fwd)))
        v = int(round(height / 2.0 + focal * (cam_h / x_fwd)))
        return u, v

    def draw_ground_rect(x0: float, x1: float, y0: float, y1: float) -> None:
        pts = np.asarray([
            proj(x0, y0), proj(x1, y0), proj(x1, y1), proj(x0, y1)
        ], dtype=np.int32)
        cv2.fillPoly(img, [pts], (235, 235, 235))

    # Left and right solid lane boundaries at y = +/- 0.20 m.
    for x_start in np.linspace(0.20, 2.20, 20):
        x_end = x_start + 0.11
        if not parking_dashes or int(round(x_start * 10)) % 2 == 0:
            draw_ground_rect(x_start, x_end, 0.19, 0.215)
            draw_ground_rect(x_start, x_end, -0.215, -0.19)

    if crosswalk_x_m is not None:
        # 5 parallel white zebra stripes across the lane (matching bfmc_track.obj).
        for lat in (-0.145, -0.0725, 0.0, 0.0725, 0.145):
            draw_ground_rect(
                crosswalk_x_m, crosswalk_x_m + 0.36, lat - 0.017, lat + 0.017
            )

    if stop_line_only_x_m is not None:
        draw_ground_rect(stop_line_only_x_m, stop_line_only_x_m + 0.03, -0.19, 0.19)

    return img


def test_crosswalk_detector_finds_zebra_stripes_and_estimates_distance():
    detector = CrosswalkDetector()
    frame = _render_synthetic_camera(crosswalk_x_m=0.52)
    result = detector.detect(frame)
    assert result["detected"] is True
    assert result["stripe_count"] >= 4
    assert result["confidence"] >= 0.65
    assert result["distance_m"] == pytest.approx(0.52, abs=0.06)
    assert result["bbox_px"] is not None


def test_crosswalk_detector_ignores_plain_lane_parking_and_single_stop_line():
    detector = CrosswalkDetector()
    assert detector.detect(_render_synthetic_camera())["detected"] is False
    assert detector.detect(_render_synthetic_camera(parking_dashes=True))["detected"] is False
    assert detector.detect(_render_synthetic_camera(stop_line_only_x_m=0.55))["detected"] is False
    assert detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))["detected"] is False


def test_decision_engine_yields_at_crosswalk_then_resumes_with_cooldown():
    decision = yaml.safe_load((CONFIG_ROOT / "development/decision.yaml").read_text(encoding="utf-8"))
    matrix = yaml.safe_load((CONFIG_ROOT / "trigger_matrix.yaml").read_text(encoding="utf-8"))
    sensor_profile = yaml.safe_load((REPO / "ros2_ws/src/car_bringup/config/rc_vehicle.yaml").read_text(encoding="utf-8"))
    scenario = yaml.safe_load((CONFIG_ROOT / "development/scenarios/lane_circuit.yaml").read_text(encoding="utf-8"))
    vehicle_profile = yaml.safe_load((CONFIG_ROOT / "rc_vehicle_reference.yaml").read_text(encoding="utf-8"))
    geometry = yaml.safe_load((CONFIG_ROOT / "vehicle_geometry.yaml").read_text(encoding="utf-8"))

    run_id = "1de8fb69-2874-49d2-bf46-c485617e6f62"
    engine = DecisionEngine(
        decision=decision,
        profile={"vehicle_profile": vehicle_profile, "vehicle_geometry": geometry},
        scenario=scenario,
        trigger_matrix=matrix,
        sensor_profile=sensor_profile,
        decision_sha256="a" * 64,
        matrix_sha256="b" * 64,
        profile_sha256="c" * 64,
        run_id=run_id,
        run_purpose="development",
    )

    def snapshot(seq: int, sim_ns: int, progress_m: float, cw: dict):
        base = {
            "schema_version": "1.0",
            "scenario_id": "lane_circuit",
            "run_id": run_id,
            "run_purpose": "development",
            "sequence": seq,
            "source_sample_sequence": seq,
            "sim_time_ns": sim_ns,
            "clock_epoch": 0,
            "freshness": {"state": "fresh", "age_s": 0.0, "timeout_s": 1.0},
            "valid": True,
        }
        return {
            "lidar": {**base, "component": "lidar", "evidence": {
                "sectors": {k: None for k in ("right_m", "front_right_m", "front_m", "front_left_m", "left_m")},
                "route_corridor": {"occupied": False, "nearest_range_m": None},
                "points_base_link": [],
            }},
            "camera": {**base, "component": "camera", "evidence": {
                "classifier": "lane_forest",
                "objects": [],
                "lane": {"shape": "straight", "marking": "solid"},
                "crosswalk": cw,
            }},
            "imu": {**base, "component": "imu", "evidence": {
                "yaw_rate_rad_s": 0.0, "lateral_acceleration_mps2": 0.0, "longitudinal_acceleration_mps2": 0.0,
            }},
            "odometry": {**base, "component": "odometry", "evidence": {
                "world_pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                "start_relative_pose": {"x_m": progress_m, "y_m": 0.0, "yaw_rad": 0.0},
                "speed_mps": 0.35, "route_progress_m": progress_m, "d_stop_m": 0.2,
            }},
            "contact": {**base, "component": "contact", "evidence": {
                "contacts": [], "ground_excluded": True, "non_ground_collision": False,
            }},
        }

    none_cw = {"detected": False, "confidence": 0.0, "stripe_count": 0, "distance_m": None}
    far_cw = {"detected": True, "confidence": 0.9, "stripe_count": 5, "distance_m": 0.90}
    near_cw = {"detected": True, "confidence": 0.9, "stripe_count": 5, "distance_m": 0.50}

    # Initial clear driving.
    res0 = engine.evaluate(snapshot(1, 1_000_000_000, 1.0, none_cw), 1_000_000_000)
    assert res0["state"]["behavior"] == "FOLLOW_ROUTE"

    # Two consecutive frames detect crosswalk ahead -> CAUTION slowdown.
    engine.evaluate(snapshot(2, 1_300_000_000, 1.2, far_cw), 1_300_000_000)
    res_approach = engine.evaluate(snapshot(3, 1_400_000_000, 1.3, far_cw), 1_400_000_000)
    assert res_approach["state"]["behavior"] == "CAUTION"
    assert res_approach["intent"]["speed_cap_mps"] == pytest.approx(0.20)

    # Close to crosswalk -> yield pause (0.0 m/s).
    res_yield = engine.evaluate(snapshot(4, 1_500_000_000, 1.4, near_cw), 1_500_000_000)
    assert res_yield["state"]["behavior"] == "CAUTION"
    assert res_yield["intent"]["speed_cap_mps"] == pytest.approx(0.0)

    # After 1.2s yield completes -> slow crossing (0.20 m/s).
    res_cross = engine.evaluate(snapshot(5, 2_800_000_000, 1.45, near_cw), 2_800_000_000)
    assert res_cross["state"]["behavior"] == "CAUTION"
    assert res_cross["intent"]["speed_cap_mps"] == pytest.approx(0.20)

    # After crossing 0.55m past the yield point -> returns to RESUME -> FOLLOW_ROUTE even if stripes still visible in cooldown.
    for step in range(6, 14):
        t = 3_000_000_000 + step * 100_000_000
        res_after = engine.evaluate(snapshot(step, t, 2.2, none_cw), t)
    assert res_after["state"]["behavior"] in {"RESUME", "FOLLOW_ROUTE"}
