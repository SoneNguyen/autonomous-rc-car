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


def test_streets_and_route_fit_between_the_painted_edges(tmp_path):
    path = tmp_path / "circuit.sdf"
    build_world(SCENARIO, path, run_purpose="development")
    world = ET.parse(path).find("world")
    road = world.find("model[@name='course_road']/link")
    # Rasterize just the boundaries at 1 cm/pixel. Lane paint and crossings
    # are traversable. Keep clearance for the truck even while it rotates.
    surface = np.ones((1000, 1600), np.uint8)

    def pixel(x, y):
        return round((x + 3.7) * 100), round((y + 1.2) * 100)

    assert len(road.findall("visual")) == 2
    mat_path = tmp_path / road.findtext("visual[@name='asphalt']/geometry/mesh/uri")
    assert "usemtl paint" in mat_path.read_text()
    assert (tmp_path / "lane_mat.mtl").is_file()
    assert (tmp_path / "lane_circuit.jpg").is_file()
    for edge in boundaries():
        points = np.array([pixel(x, y) for x, y in edge], dtype=np.int32)
        cv2.polylines(surface, [points], True, 0, 4)

    geometry = yaml.safe_load((SCENARIO.parents[2] / "vehicle_geometry.yaml").read_text())["vehicle"]
    radius = math.hypot(geometry["length_m"]["value"], geometry["width_m"]["value"]) / 2
    distances = cv2.distanceTransform(surface, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    drivable = (distances > 100 * radius).astype(np.uint8)
    cv2.floodFill(drivable, None, pixel(0, 0), 2)

    def connected(point):
        x, y = pixel(*point)
        return drivable[y, x] == 2

    route = [(x, y) for x, y, _ in world_route(yaml.safe_load(SCENARIO.read_text()))]
    spawn = world.findtext("model[@name='gazebo_truck']/pose").split()
    assert tuple(map(float, spawn[:2])) == pytest.approx(route[0])
    for line in [route, *(points for _, points in centerlines())]:
        for start, end in zip(line, line[1:]):
            for point in np.linspace(start, end, math.ceil(math.dist(start, end) / 0.05) + 1):
                assert connected(point), point
    # Six blocks, the roundabout island and the area beyond the perimeter.
    for point in [(0, 1.8), (3, 1.8), (8, 1.8), (0, 5.4), (3, 5.4), (8, 5.4), (10, 3.6), (-3.6, 0)]:
        assert not connected(point), point


def test_right_lane_center_follows_each_direction_and_bend():
    scenario = yaml.safe_load(SCENARIO.read_text())
    route = list(world_route(scenario))
    assert route[0] == pytest.approx((0, -0.30, 0))
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:]))
    assert length == pytest.approx(scenario["route"]["length_m"]["value"], abs=1e-6)

    # Divider endpoints for the seven straight approaches in travel order.
    straights = [((0, 0), (4.25, 0)), ((5.4, 1.15), (5.4, 2.45)),
                 ((6.55, 3.6), (8.267949, 3.6)), ((10, 5.332051), (10, 5.55)),
                 ((8.35, 7.2), (-0.85, 7.2)), ((-2.5, 5.55), (-2.5, 4.75)),
                 ((-1.35, 3.6), (3.8, 3.6))]
    straight_edges = [(a, b) for a, b in zip(route, route[1:]) if a[2] == b[2]]
    assert len(straight_edges) == len(straights)
    for (a, b), (start, end) in zip(straight_edges, straights):
        dx, dy = np.subtract(end, start) / math.dist(start, end)
        for point, divider in ((a, start), (b, end)):
            assert np.subtract(point[:2], divider) == pytest.approx((0.30*dy, -0.30*dx), abs=2e-6)
            assert divider_at(*point) == pytest.approx(divider, abs=2e-6)

    # Left turns follow the outer lane, right turns the inner lane.
    turns = [((4.25, 1.15), 1.45), ((6.55, 2.45), 0.85),
             ((10-math.sqrt(3), 2.6), 0.70), ((10, 3.6), 1.30),
             ((11, 3.6+math.sqrt(3)), 0.70), ((8.35, 5.55), 1.95),
             ((-0.85, 5.55), 1.95), ((-1.35, 4.75), 1.45)]
    for point in route:
        if not any(point in edge for edge in straight_edges):
            assert any(abs(math.dist(point[:2], center) - radius) < 2e-6
                       for center, radius in turns), point


def test_scoring_distinguishes_dash_gaps_from_unmarked_junctions():
    lines = list(centerlines())
    assert marking_at(2.7, 0, lines) == "dashed"
    assert marking_at(5.4, 1.8, lines) == "solid"
    assert marking_at(1.5, 3.6, lines) is None
    assert marking_at(11, 3.6, lines) is None


def test_circuit_uses_native_visual_and_isolates_lidar(tmp_path):
    path = tmp_path / "circuit.sdf"
    build_world(SCENARIO, path, run_purpose="development")
    world = ET.parse(path).find("world")
    assert float(world.findtext("physics/max_step_size")) == 0.005
    assert world.find("model[@name='gazebo_truck_visual']") is None
    base = world.find("model[@name='gazebo_truck']/link[@name='base_link']")
    assert base.findtext("sensor[@name='front_camera']/update_rate") == "15"
    mask = int(base.findtext("sensor[@name='front_lidar']/lidar/visibility_mask"))
    assert mask & 1
    for source, name in [(base, "circuit_suv"), (world, "landscaping")]:
        visual = source.find(f".//visual[@name='{name}']")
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
