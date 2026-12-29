"""Drive the interactive lane graph without a display or Gazebo process."""

import math
from pathlib import Path
import random
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from free_roam import Network
from generate_obstacle_course_world import build_world
from score_lane_run import SCENARIO


def test_all_turns_connect_inside_the_painted_road():
    net = Network()
    for _, end, path in net.edges:
        uv = np.rint((path + (3.7, 1.2)) * 100).astype(int)
        assert net.clearance[uv[:, 1], uv[:, 0]].min() > .20
        steps = np.diff(path, axis=0)
        assert np.min(np.linalg.norm(steps, axis=1)) > .001
        assert net.outgoing[end]
        for i in net.outgoing[end]:
            following = net.edges[i][2]
            np.testing.assert_allclose(path[-1], following[0], atol=1e-6)
            a, b = steps[-1], following[1] - following[0]
            assert a @ b > .97 * np.linalg.norm(a) * np.linalg.norm(b)


def test_nearest_selects_the_right_lane_in_either_direction():
    net = Network()
    for y, direction in ((-.23, 1), (.23, -1)):
        edge, index, (x, lane, yaw) = net.nearest(3., y)
        assert x == pytest.approx(3., abs=.03)
        assert lane == pytest.approx(-.30 * direction)
        assert math.cos(yaw) == pytest.approx(direction)
        net.reset(edge, index)
        assert net.path[0] == pytest.approx((x, lane))


def test_rolling_route_is_bounded_and_takes_different_exits():
    net = Network(random.Random(4))
    net.reset(*net.nearest(0., -.3)[:2])
    longest = max(len(path) for _, _, path in net.edges)
    visited = set()
    for _ in range(500):
        visited.add(net.end)
        assert 85 <= len(net.path) < 85 + longest
        net.path = net.path[-1:]
        net.extend()
    assert len(visited) > 20


def test_pass_hold_merge_and_blocked_road():
    net = Network(random.Random(4))
    edge, index, pose = net.nearest(4.5, 7.5)
    net.reset(edge, index)
    assert net.target(pose, [(-1., 0.)], 0)[2] == "CRUISE"
    speed, steer, mode = net.target(pose, [(1.35, 0.)], 1)
    assert mode == "PASSING" and 0 < speed < .35 and steer > 0
    assert net.target(pose, [], 1.5)[2] == "PASSING"
    assert net.target(pose, [], 4)[2] == "CRUISE"
    wall = [(1., i * .1) for i in range(-4, 10)]
    assert net.target(pose, wall, 5) == (0., 0., "BLOCKED")
    assert net.target(pose, [], 6)[2] == "CRUISE"


def test_interactive_world_is_lightweight_and_has_a_reusable_barrel(tmp_path):
    path = tmp_path / "interactive.sdf"
    build_world(SCENARIO, path, run_purpose="development", interactive=True)
    world = ET.parse(path).find("world")
    assert world.findtext("scene/shadows") == "false"
    assert world.find(".//sensor[@name='front_camera_segmentation']") is None
    scan = world.find(".//sensor[@name='front_lidar']/lidar/scan/horizontal")
    assert float(scan.findtext("max_angle")) - float(scan.findtext("min_angle")) == pytest.approx(math.tau)
    camera = world.find(".//sensor[@name='front_camera']")
    assert camera.findtext("camera/image/width") == "320"
    barrel = world.find("model[@name='traffic_barrel']")
    assert float(barrel.findtext("pose").split()[2]) < 0.
    assert barrel.find("link/collision") is not None


def test_manual_heading_selects_the_correct_lane_and_exit():
    net = Network()
    assert net.nearest(3., -.3, math.pi)[2][1] == pytest.approx(.3)
    assert net.nearest(3., .3, 0.)[2][1] == pytest.approx(-.3)
    for yaw in (0., math.pi / 2, math.pi, -math.pi / 2):
        _, _, landing = net.nearest(1.5, 3.6, yaw)
        assert math.cos(landing[2] - yaw) == pytest.approx(1.)


def test_drop_requires_pause_keeps_exact_xy_yaw_and_rejects_overlap():
    from unittest.mock import Mock
    from drive_interactive import InteractiveDriver, Pose

    driver = Mock(network=Network(), post=None, paused=False)
    event = Pose(name="drop", id=42)
    event.position.x, event.position.y = 3., -.3
    heading = math.radians(165)
    event.orientation.z = math.sin(heading / 2)
    event.orientation.w = math.cos(heading / 2)
    InteractiveDriver.pointer(driver, event, None)
    driver.move.assert_not_called()
    assert driver.feedback.publish.call_args.args[0].name == "cancel"
    driver.paused = True
    InteractiveDriver.pointer(driver, event, None)
    assert driver.move.call_args.args[1:4] == pytest.approx((3., -.3, heading))
    result = driver.feedback.publish.call_args.args[0]
    assert result.name == "placed" and result.id == 42
    driver.post = (3., -.3)
    InteractiveDriver.pointer(driver, event, None)
    driver.move.assert_called_once()
    assert driver.feedback.publish.call_args.args[0].name == "cancel"


def test_default_runs_indefinitely_and_demo_keeps_reference_route(monkeypatch):
    from unittest.mock import Mock
    import run_obstacle_course as runner

    monkeypatch.setattr(runner, "_ros_runtime_paths", lambda: ("ros", "overlay"))
    monkeypatch.setattr(runner, "_check_ros_runtime", lambda *_: {})
    is_file = Path.is_file
    monkeypatch.setattr(Path, "is_file", lambda path: path.name.endswith(".xml.gz") or is_file(path))
    launch = Mock(side_effect=SystemExit)
    demo = Mock(side_effect=SystemExit)
    monkeypatch.setattr(runner.os, "execvp", launch)
    monkeypatch.setattr(runner, "_run_one", demo)
    with pytest.raises(SystemExit):
        runner.main([])
    assert "control:=roam" in launch.call_args.args[1]
    demo.assert_not_called()
    with pytest.raises(SystemExit):
        runner.main(["--demo"])
    launch.assert_called_once()
    assert demo.call_args.kwargs["wall_timeout_s"] == 450


@pytest.mark.parametrize("x,y,degrees", [
    (3., -.30, 180), (3., 0., 90), (3., .57, 5), (4.5, 7.5, 90),
    (-.85, 2.48, -90), (-.85, 2.48, 150), (-.85, 2.48, 300),
    (5.4, 3.6, 131), (5.8, 5.4, -120), (11.3, 3.6, 270),
])
def test_recovery_drives_to_a_lane_under_steering_and_acceleration_limits(x, y, degrees):
    net = Network(random.Random(5))
    net.rejoin()
    yaw = math.radians(degrees)
    speed = yaw_rate = 0.
    for tick in range(520):
        target, steering, mode = net.target((x, y, yaw), [], tick*.05, speed)
        if not net.recovering:
            break
        assert mode != "BLOCKED"
        assert abs(steering) <= .45
        # Move using only the commands. No change to pose is made by the planner.
        speed += np.clip(target-speed, -.02, .025)
        yaw_rate += np.clip(target*math.tan(steering)/.27-yaw_rate, -.02, .025)
        x += .05*(speed*math.cos(yaw) - .135*math.sin(yaw)*yaw_rate)
        y += .05*(speed*math.sin(yaw) + .135*math.cos(yaw)*yaw_rate)
        yaw += .05*yaw_rate
        assert net.recovery.on_surface(x, y)
    assert mode == "CRUISE"
    assert math.dist(net.path[0], (x, y)) < .13
    dx, dy = net.path[1] - net.path[0]
    assert math.cos(math.atan2(dy, dx)-yaw) > .97


def test_recovery_stops_for_new_rear_return_and_can_retry():
    net = Network()
    pose = (4., -.3, 0.)
    net.rejoin()
    assert net.target(pose, [(.27, 0.)], 0.)[0] < 0
    assert net.target(pose, [(.27, 0.), (-.29, 0.)], .05) == (0., 0., "BLOCKED")
    assert net.target(pose, [(.27, 0.), (-.29, 0.)], 1.) == (0., 0., "BLOCKED")
    assert net.target(pose, [], 2.)[2] == "CRUISE"


def test_rear_returns_do_not_pollute_forward_sectors_or_reference_scans():
    from car_decision.evidence_common import lidar_payload

    args = dict(ranges=[.41], angle_min=math.pi, angle_increment=.01, range_min=.05,
                range_max=8., lidar_pose=[.11, 0., 0., 0., 0., 0.],
                sector_boundaries=[-1.57, -.9, -.3, .3, .9, 1.57], corridor_half_width_m=.2)
    assert not lidar_payload(**args)["points_base_link"]
    scan = lidar_payload(**args, include_rear=True)
    assert scan["points_base_link"][0]["x_m"] == pytest.approx(-.3)
    assert all(value is None for value in scan["sectors"].values())
    assert not scan["route_corridor"]["occupied"]


def test_resume_from_crosswise_drop_never_sets_pose_again():
    from unittest.mock import Mock
    from drive_interactive import InteractiveDriver, Pose

    driver = Mock(network=Network(), paused=True, post=None)
    clock = driver.get_clock.return_value.now.return_value
    clock.nanoseconds = 1_000_000_000
    event = Pose(name="drop", id=8)
    event.position.x, event.position.y = 3., .16
    heading = math.pi/2
    # A drag without a rotation event must preserve the original heading.
    InteractiveDriver.pointer(driver, event, (4., -.3, heading))
    assert driver.move.call_args.args[1:4] == pytest.approx((3., .16, heading))
    driver.paused = False
    driver.input.empty.return_value = True
    clock.nanoseconds += 400_000_000
    pose = {"x_m": 3., "y_m": .16, "yaw_rad": heading}
    driver.records = {
        name: {"valid": True, "sim_time_ns": clock.nanoseconds, "evidence": sample}
        for name, sample in [
            ("odometry", {"world_pose": pose, "speed_mps": 0.}),
            ("lidar", {"points_base_link": []}), ("contact", {}),
        ]
    }
    InteractiveDriver.tick(driver)
    clock.nanoseconds += 50_000_000
    InteractiveDriver.tick(driver)
    assert driver.last_state in {"REJOINING", "REVERSING"}
    driver.move.assert_called_once()


def test_road_and_parking_are_valid_drop_surfaces_but_islands_are_not():
    planner = Network().recovery
    assert planner.on_surface(3., .57)
    assert planner.on_surface(-.85, 2.48)
    assert not planner.on_surface(10., 3.6)
    assert not planner.on_surface(300., 0.)
