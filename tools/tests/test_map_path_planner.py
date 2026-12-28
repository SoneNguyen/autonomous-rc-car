"""Tests for map scanning, auto waypoint/goal planning, crosswalk detection, and random tracks."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from generate_obstacle_course_world import SCENARIO, build_world
from map_path_planner import (
    build_planned_scenario,
    plan_route,
    render_plan_preview,
    scan_track_map,
)
from random_track_generator import generate_random_track_obj
from validate_obstacle_course_config import validate_scenario_semantics


TEACHER_OBJ = ROOT / "simulation/worlds/bfmc_track.obj"


def test_scan_teacher_map_detects_crosswalk_and_main_road_network():
    scanned = scan_track_map(TEACHER_OBJ)
    assert len(scanned.crosswalks) == 1
    cw = scanned.crosswalks[0]
    assert cw.stripe_count == 5
    assert cw.center_x == pytest.approx(0.467, abs=0.05)
    assert cw.center_y == pytest.approx(-2.398, abs=0.05)
    assert len(scanned.main_chains) == 5
    assert len(scanned.connectors) >= 6


def test_teacher_map_auto_plans_route_and_auto_goal_from_default_and_random_starts():
    scanned = scan_track_map(TEACHER_OBJ)
    base_scenario = yaml.safe_load((ROOT / SCENARIO).read_text(encoding="utf-8"))

    # Default start on teacher's map with auto-generated final destination.
    fixed_plan = plan_route(
        scanned,
        seed=87002,
        random_start=False,
        start_pose_world=(-2.5413, -0.3139, -1.570796),
    )
    assert fixed_plan.route_length_m >= 6.5
    assert fixed_plan.min_turn_radius_m >= 0.35
    assert len(fixed_plan.crosswalks_on_route) >= 1
    assert math.dist(fixed_plan.start_pose[:2], fixed_plan.goal_pose[:2]) >= 1.0
    planned_sc = build_planned_scenario(base_scenario, fixed_plan, map_mode="teacher")
    validate_scenario_semantics(planned_sc)

    # Multiple random start points on teacher's map produce distinct valid starts & auto goals.
    starts = set()
    for seed in (101, 202, 303):
        plan = plan_route(scanned, seed=seed, random_start=True)
        assert plan.route_length_m >= 6.5
        assert plan.min_turn_radius_m >= 0.35
        assert len(plan.waypoints_world) >= 20
        assert math.dist(plan.start_pose[:2], plan.goal_pose[:2]) >= 0.5
        starts.add((round(plan.start_pose[0], 1), round(plan.start_pose[1], 1)))
        sc = build_planned_scenario(base_scenario, plan, map_mode="teacher")
        validate_scenario_semantics(sc)
    assert len(starts) >= 2


@pytest.mark.parametrize(
    "topology,seed",
    [
        ("dual_loop_cross", 11),
        ("stadium_dual_lane", 22),
        ("chicane_loop", 33),
    ],
)
def test_random_map_generator_and_scanner_auto_plan_end_to_end(tmp_path, topology, seed):
    obj_path = tmp_path / f"{topology}_{seed}.obj"
    meta = generate_random_track_obj(obj_path, seed=seed, topology=topology)
    scanned = scan_track_map(obj_path)
    assert len(scanned.crosswalks) == len(meta["expected_crosswalks"])
    for expected in meta["expected_crosswalks"]:
        assert any(
            math.hypot(cw.center_x - expected["center_x"], cw.center_y - expected["center_y"]) < 0.12
            for cw in scanned.crosswalks
        )
    plan = plan_route(scanned, seed=seed, random_start=True)
    assert plan.route_length_m >= 6.5
    assert plan.min_turn_radius_m >= 0.35
    assert len(plan.crosswalks_on_route) >= 1
    preview = tmp_path / f"{topology}_{seed}.png"
    render_plan_preview(scanned, plan, preview)
    assert preview.is_file() and preview.stat().st_size > 1000


def test_build_world_auto_plan_adds_goal_marker_and_writes_planned_scenario(tmp_path):
    world_out = tmp_path / "lane_circuit.sdf"
    sc_out = tmp_path / "planned.yaml"
    sum_out = tmp_path / "plan.json"
    prev_out = tmp_path / "plan.png"

    meta = build_world(
        SCENARIO,
        world_out,
        run_purpose="development",
        auto_plan=True,
        map_mode="teacher",
        random_start=True,
        plan_seed=101,
        planned_scenario_output=sc_out,
        plan_summary_output=sum_out,
        plan_preview_output=prev_out,
    )
    assert sc_out.is_file()
    assert sum_out.is_file()
    assert prev_out.is_file()
    assert "auto_goal_marker" in meta["entity_ids"]
    world = ET.parse(world_out).find("world")
    marker = world.find("model[@name='auto_goal_marker']")
    assert marker is not None
    # Goal marker must be LiDAR-invisible (visibility_flags=2) and non-colliding.
    assert marker.find(".//collision") is None
    assert all(v.text == "2" for v in marker.findall(".//visibility_flags"))
    validate_scenario_semantics(yaml.safe_load(sc_out.read_text(encoding="utf-8")))
