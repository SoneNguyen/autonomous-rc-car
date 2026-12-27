"""Keep the painted street network connected as the route and layout change."""

import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from generate_obstacle_course_world import WorldGenerationError, build_world, load_tracked_scenario
from freeze_obstacle_course_inputs import collect_input_paths
import run_obstacle_course as runner
from lane_circuit import boundaries, centerlines
from score_lane_run import SCENARIO, divider_at, marking_at, world_route
from train_lane_model import dataset, render_road
from car_decision.lane_model import MODEL_NAMES, LaneModel, features


def test_bfmc_track_and_route_fit_within_map_bounds(tmp_path):
    path = tmp_path / "circuit.sdf"
    build_world(SCENARIO, path, run_purpose="development")
    world = ET.parse(path).find("world")
    track = world.find("model[@name='bfmc_track']/link[@name='track_link']")
    assert track is not None
    visual = track.find("visual[@name='track_visual']")
    assert visual is not None
    size_x, size_y, _ = map(float, visual.findtext("geometry/box/size").split())
    assert (size_x, size_y) == pytest.approx((6.8, 6.4))
    markings = track.find("visual[@name='track_markings']")
    assert markings is not None
    mesh_uri = markings.findtext("geometry/mesh/uri")
    assert mesh_uri == "bfmc_track.obj"
    assert (tmp_path / mesh_uri).is_file()

    route = [(x, y) for x, y, _ in world_route(yaml.safe_load(SCENARIO.read_text()))]
    spawn = world.findtext("model[@name='gazebo_truck']/pose").split()
    assert tuple(map(float, spawn[:2])) == pytest.approx(route[0])
    for x, y in route:
        assert -size_x / 2 <= x <= size_x / 2
        assert -size_y / 2 <= y <= size_y / 2


def test_scenario_route_length_matches_waypoints():
    scenario = yaml.safe_load(SCENARIO.read_text())
    route = list(world_route(scenario))
    assert len(route) >= 2
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:]))
    assert length == pytest.approx(scenario["route"]["length_m"]["value"], abs=1e-6)


def test_scoring_distinguishes_dash_gaps_from_unmarked_junctions():
    lines = list(centerlines())
    assert marking_at(3.5, 0.0, lines) == "dashed"
    assert marking_at(3.5, 5.0, lines) == "dashed"
    assert marking_at(3.5, 2.5, lines) is None


def test_circuit_uses_native_visual_and_isolates_lidar(tmp_path):
    path = tmp_path / "circuit.sdf"
    build_world(SCENARIO, path, run_purpose="development")
    world = ET.parse(path).find("world")
    assert float(world.findtext("physics/max_step_size")) == 0.001
    assert world.find("model[@name='gazebo_truck_visual']") is None
    base = world.find("model[@name='gazebo_truck']/link[@name='base_link']")
    assert base.findtext("sensor[@name='front_camera']/update_rate") == "15"
    mask = int(base.findtext("sensor[@name='front_lidar']/lidar/visibility_mask"))
    assert mask & 1
    visual = base.find(".//visual[@name='circuit_suv']")
    if visual is not None:
        assert not (mask & int(visual.findtext("visibility_flags")))
        mesh = visual.findtext("geometry/mesh/uri").removeprefix("model://")
        glb = (ROOT / "simulation/models" / mesh).read_bytes()
        assert glb[:4] == b"glTF"
        chunk_size = int.from_bytes(glb[12:16], "little")
        metadata = json.loads(glb[20:20 + chunk_size])
        # Catch accidental replacement with the hundreds of original materials.
        assert sum(len(m["primitives"]) for m in metadata["meshes"]) <= 24


def test_lane_features_preserve_dash_gaps_and_handle_missing_paint(tmp_path):
    solid, dashed = [render_road(np.random.default_rng(87), 0, style) for style in (0, 1)]
    assert features(solid)[-1] < features(dashed)[-1]
    samples, labels = dataset(87, 10)
    for column, name in enumerate(MODEL_NAMES):
        forest = cv2.ml.RTrees_create()
        forest.train(samples, cv2.ml.ROW_SAMPLE, labels[:, column].copy())
        forest.save(str(tmp_path / f"{name}.xml.gz"))
    model = LaneModel(tmp_path)
    frame = np.zeros((120, 160, 3), np.uint8)
    frame[70:] = solid[..., None]
    assert model.classify(frame)["marking"] in ("solid", "dashed")
    assert model.classify(np.zeros((480, 640, 3), np.uint8)) == {
        "shape": "unknown", "marking": "unknown"
    }


def test_only_circuit_inputs_are_active():
    assert list(SCENARIO.parent.glob("*.yaml")) == [SCENARIO]
    assert list((ROOT / "simulation/worlds").rglob("*.sdf")) == [ROOT / "simulation/worlds/lane_circuit.sdf"]
    inputs = collect_input_paths()
    assert SCENARIO.relative_to(ROOT) in inputs
    assert all("archive" not in path.parts for path in inputs)
    with pytest.raises(WorldGenerationError, match="Only"):
        load_tracked_scenario(SCENARIO.with_name("barrier_tuning.yaml"))


@pytest.mark.parametrize("args", [["--scenario", "S0"], ["--scenario-config", "archive/old.yaml"]])
def test_runner_rejects_retired_maps(args):
    with pytest.raises(SystemExit) as error:
        runner.main(args)
    assert error.value.code == 2


def test_launch_uses_circuit_and_one_command_bridge():
    launch = (ROOT / "ros2_ws/src/car_bringup/launch/obstacle_course.launch.py").read_text()
    assert 'DeclareLaunchArgument("scenario", default_value="lane_circuit")' in launch
    assert 'DeclareLaunchArgument("control", default_value="autonomous")' in launch
    assert 'gz_args.extend(["-s", "--headless-rendering"])' in launch
    assert 'executable="safe_drive_controller"' in launch
    assert 'executable="manual_twist_adapter"' in launch
    assert "vehicle_visual_overlay" not in launch
    assert "fetch_obstacle_course_assets" not in launch
    bridge = yaml.safe_load((SCENARIO.parents[2] / "bridge.yaml").read_text())
    commands = [item["gz_topic_name"] for item in bridge if item["direction"] == "ROS_TO_GZ"]
    assert commands == ["/model/gazebo_truck/cmd_vel"]
