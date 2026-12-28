#!/usr/bin/env python3
"""Generate a deterministic scenario world from tracked Obstacle course inputs."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

REPO = Path(__file__).resolve().parents[1]
CONFIG_ROOT = Path("ros2_ws/src/car_bringup/config/obstacle_course")
SCENARIO = CONFIG_ROOT / "development/scenarios/lane_circuit.yaml"
BASE_WORLD = Path("simulation/worlds/lane_circuit.sdf")


class WorldGenerationError(ValueError):
    """A Obstacle course scenario or world input is invalid."""


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _is_tracked(path: Path) -> bool:
    try:
        relative = path.resolve().relative_to(REPO).as_posix()
    except ValueError:
        return False
    result = subprocess.run(
        ["git", "ls-files", "--error-unmatch", relative],
        cwd=REPO, capture_output=True, text=True, check=False,
    )
    return result.returncode == 0


def _measurement(record: dict, label: str) -> float:
    if not isinstance(record, dict) or "value" not in record:
        raise WorldGenerationError(f"{label} must be a unit-bearing measurement")
    return float(record["value"])


def _pose(scenario_pose: dict, *, z: float = 0.0) -> tuple[float, float, float, float]:
    return (
        _measurement(scenario_pose["x"], "pose.x"),
        _measurement(scenario_pose["y"], "pose.y"),
        z,
        _measurement(scenario_pose["yaw"], "pose.yaw"),
    )


def load_tracked_scenario(scenario_path: Path) -> dict:
    """Load a fixed-seed obstacle-course scenario file."""
    source = scenario_path if scenario_path.is_absolute() else REPO / scenario_path
    source = source.resolve()
    if source != (REPO / SCENARIO).resolve():
        raise WorldGenerationError(f"Only {SCENARIO} is active. Previous maps are in archive/.")
    if not _is_tracked(source):
        raise WorldGenerationError(f"scenario must be tracked before generation: {source.relative_to(REPO)}")
    try:
        scenario = yaml.safe_load(source.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise WorldGenerationError(f"cannot load scenario {source}: {exc}") from exc
    if not isinstance(scenario, dict) or not isinstance(scenario.get("seed"), int) or scenario["seed"] <= 0:
        raise WorldGenerationError("scenario must contain a positive fixed integer seed")
    if scenario.get("run_purpose") != "development":
        raise WorldGenerationError("The circuit requires run_purpose: development")
    if scenario.get("obstacles") or scenario.get("fault_injections"):
        raise WorldGenerationError("The circuit has no staged obstacles or faults")
    if source.stem != scenario.get("scenario_id"):
        raise WorldGenerationError("scenario file name must match scenario_id")
    if scenario.get("world_path") != BASE_WORLD.as_posix():
        raise WorldGenerationError(f"scenario world_path must be {BASE_WORLD.as_posix()}")
    from validate_obstacle_course_config import validate_scenario_semantics
    try:
        validate_scenario_semantics(scenario)
    except (ValueError, KeyError, TypeError) as exc:
        raise WorldGenerationError(str(exc)) from exc
    return scenario


def load_runtime_scenario(scenario_path: Path) -> dict:
    """Load either the tracked scenario or a generated planned scenario in artifacts/."""
    source = scenario_path if scenario_path.is_absolute() else REPO / scenario_path
    source = source.resolve()
    artifacts_cfg = (REPO / "artifacts/obstacle-course/config").resolve()
    if source == (REPO / SCENARIO).resolve():
        return load_tracked_scenario(source)
    if not source.is_relative_to(artifacts_cfg):
        raise WorldGenerationError(f"Only {SCENARIO} or generated scenarios in artifacts/obstacle-course/config/ are active.")
    try:
        scenario = yaml.safe_load(source.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise WorldGenerationError(f"cannot load scenario {source}: {exc}") from exc
    if not isinstance(scenario, dict):
        raise WorldGenerationError("planned scenario must be a YAML mapping")
    from validate_obstacle_course_config import validate_scenario_semantics
    try:
        validate_scenario_semantics(scenario)
    except (ValueError, KeyError, TypeError) as exc:
        raise WorldGenerationError(str(exc)) from exc
    return scenario


def _set_child_text(parent: ET.Element, tag: str, text: str) -> None:
    child = parent.find(tag)
    if child is None:
        child = ET.Element(tag)
        parent.insert(0, child)
    child.text = text


def _f(value: float) -> str:
    return format(float(value), ".12g")


def _goal_marker_element(x: float, y: float, yaw: float) -> ET.Element:
    """Create a visual-only, LiDAR-invisible ground marker for the auto-generated goal."""
    return ET.fromstring(f"""
    <model name="auto_goal_marker">
      <static>true</static>
      <pose>{_f(x)} {_f(y)} 0.003 0 0 {_f(yaw)}</pose>
      <link name="goal_link">
        <visual name="goal_disc">
          <cast_shadows>false</cast_shadows>
          <visibility_flags>2</visibility_flags>
          <geometry>
            <cylinder>
              <radius>0.13</radius>
              <length>0.002</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.1 0.85 0.35 1</ambient>
            <diffuse>0.1 0.9 0.35 1</diffuse>
            <emissive>0.05 0.4 0.15 1</emissive>
          </material>
        </visual>
        <visual name="goal_center">
          <pose>0 0 0.0015 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <visibility_flags>2</visibility_flags>
          <geometry>
            <cylinder>
              <radius>0.055</radius>
              <length>0.002</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.95 0.95 0.95 1</ambient>
            <diffuse>0.95 0.95 0.95 1</diffuse>
          </material>
        </visual>
      </link>
    </model>""")


def build_world(
    scenario_path: Path,
    output_path: Path | None = None,
    *,
    run_purpose: str | None = None,
    auto_plan: bool = False,
    map_mode: str = "teacher",
    random_start: bool = False,
    plan_seed: int | None = None,
    planned_scenario_output: Path | None = None,
    plan_summary_output: Path | None = None,
    plan_preview_output: Path | None = None,
) -> dict:
    scenario_source = scenario_path if scenario_path.is_absolute() else REPO / scenario_path
    scenario_source = scenario_source.resolve()
    scenario = load_tracked_scenario(scenario_source)
    if run_purpose not in (None, "development"):
        raise WorldGenerationError("The lane circuit requires development mode")
    if map_mode not in {"teacher", "random"}:
        raise WorldGenerationError("map_mode must be 'teacher' or 'random'")
    base_path = REPO / BASE_WORLD
    if not base_path.is_file():
        raise WorldGenerationError(f"base world is missing: {BASE_WORLD}")
    try:
        root = ET.parse(base_path).getroot()
    except ET.ParseError as exc:
        raise WorldGenerationError(f"base world is invalid: {exc}") from exc
    world = root.find("world")
    if world is None or world.get("name") != "obstacle_course":
        raise WorldGenerationError("base world must contain world name obstacle_course")

    vehicle_include = next((
        include for include in world.findall("include")
        if include.findtext("name") == "gazebo_truck"
    ), None)
    if vehicle_include is None:
        raise WorldGenerationError("base world is missing the gazebo_truck model include")
    if output_path is None:
        output_path = REPO / "artifacts/obstacle-course/worlds" / f"{scenario['scenario_id']}.sdf"
    elif not output_path.is_absolute():
        output_path = REPO / output_path
    output_path = output_path.resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    effective_seed = int(plan_seed) if plan_seed is not None else int(scenario["seed"])
    target_mesh = output_path.parent / "bfmc_track.obj"
    if map_mode == "random":
        from random_track_generator import generate_random_track_obj
        generate_random_track_obj(target_mesh, seed=effective_seed)
    else:
        track_mesh = REPO / "simulation/worlds/bfmc_track.obj"
        if not track_mesh.is_file():
            raise WorldGenerationError(f"track markings mesh is missing: {track_mesh}")
        shutil.copy2(track_mesh, target_mesh)

    plan_summary = None
    goal_pose = None
    if auto_plan or map_mode == "random" or random_start:
        from map_path_planner import (
            build_planned_scenario,
            plan_route,
            plan_to_summary_dict,
            render_plan_preview,
            scan_track_map,
        )
        from validate_obstacle_course_config import validate_scenario_semantics

        scanned = scan_track_map(target_mesh)
        base_start = _pose(scenario["start_pose"])
        use_fixed_start = (not random_start) and (map_mode == "teacher")
        plan = plan_route(
            scanned,
            seed=effective_seed,
            random_start=not use_fixed_start,
            start_pose_world=(base_start[0], base_start[1], base_start[3]) if use_fixed_start else None,
        )
        scenario = build_planned_scenario(scenario, plan, map_mode=map_mode)
        validate_scenario_semantics(scenario)
        goal_pose = plan.goal_pose
        plan_summary = {
            "map_mode": map_mode,
            **plan_to_summary_dict(plan),
        }
        if planned_scenario_output is not None:
            out_sc = planned_scenario_output if planned_scenario_output.is_absolute() else REPO / planned_scenario_output
            out_sc.parent.mkdir(parents=True, exist_ok=True)
            out_sc.write_text(yaml.safe_dump(scenario, sort_keys=False), encoding="utf-8")
        if plan_summary_output is not None:
            out_sum = plan_summary_output if plan_summary_output.is_absolute() else REPO / plan_summary_output
            out_sum.parent.mkdir(parents=True, exist_ok=True)
            out_sum.write_text(json.dumps(plan_summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        if plan_preview_output is not None:
            out_prev = plan_preview_output if plan_preview_output.is_absolute() else REPO / plan_preview_output
            render_plan_preview(scanned, plan, out_prev)

    start = _pose(scenario["start_pose"], z=0.0675)
    _set_child_text(vehicle_include, "pose", " ".join(_f(value) for value in (*start[:3], 0.0, 0.0, start[3])))
    if goal_pose is not None:
        world.append(_goal_marker_element(*goal_pose))
    # Attach the body directly so Gazebo interpolates it with the physics model.
    truck = ET.parse(REPO / "simulation/models/rc_car/model.sdf").find("model")
    truck.insert(0, vehicle_include.find("pose"))
    truck.extend(vehicle_include.findall("plugin"))
    # Layer 2 contains the truck exterior, goal marker, and camera-only scenery.
    lidar = truck.find(".//sensor[@name='front_lidar']/lidar")
    ET.SubElement(lidar, "visibility_mask").text = "1"
    world.remove(vehicle_include)
    world.append(truck)
    entity_ids = [model.get("name") for model in world.findall("model")]

    ET.indent(root, space="  ")
    payload = ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(payload)

    source_paths = [
        BASE_WORLD, scenario_source.relative_to(REPO),
        Path("tools/lane_circuit.py"),
        Path("simulation/models/rc_car/circuit_suv.glb"),
        Path("simulation/models/rc_car/circuit_scenery.glb"),
        Path("simulation/models/rc_car/model.sdf"),
    ]
    result = {
        "scenario_id": scenario["scenario_id"],
        "seed": scenario["seed"],
        "run_purpose": scenario["run_purpose"],
        "map_mode": map_mode,
        "world_path": output_path.relative_to(REPO).as_posix() if output_path.is_relative_to(REPO) else str(output_path),
        "world_sha256": hashlib.sha256(payload).hexdigest(),
        "scenario_sha256": _sha256(scenario_source),
        "entity_ids": entity_ids,
        "fragment_ids": [],
        "source_sha256": {
            path.as_posix(): _sha256(REPO / path)
            for path in source_paths
        },
    }
    if plan_summary is not None:
        result["plan"] = plan_summary
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario-config", type=Path, default=SCENARIO)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--run-purpose", choices=["development"])
    parser.add_argument("--auto-plan", action="store_true")
    parser.add_argument("--map-mode", choices=["teacher", "random"], default="teacher")
    parser.add_argument("--random-start", action="store_true")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--planned-scenario-output", type=Path)
    parser.add_argument("--plan-summary-output", type=Path)
    parser.add_argument("--plan-preview-output", type=Path)
    args = parser.parse_args(argv)
    try:
        metadata = build_world(
            args.scenario_config,
            args.output,
            run_purpose=args.run_purpose,
            auto_plan=args.auto_plan,
            map_mode=args.map_mode,
            random_start=args.random_start,
            plan_seed=args.seed,
            planned_scenario_output=args.planned_scenario_output,
            plan_summary_output=args.plan_summary_output,
            plan_preview_output=args.plan_preview_output,
        )
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        print(f"generate_obstacle_course_world: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(metadata, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
