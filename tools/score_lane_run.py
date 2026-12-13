#!/usr/bin/env python3
"""Compare unique front-camera samples to the lane 75 cm ahead of the truck."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml

from lane_circuit import RIGHT_LANE_OFFSET, centerlines


SCENARIO = (Path(__file__).resolve().parents[1] / "ros2_ws/src/car_bringup/config"
            / "obstacle_course/development/scenarios/lane_circuit.yaml")


def fresh_samples(path):
    """Evidence publishes faster than the camera, so count each sample once."""
    previous = None
    with path.open() as stream:
        for line in stream:
            record = json.loads(line)
            if record["scenario_id"] != "lane_circuit":
                raise ValueError(f"Expected a lane_circuit run in {path.parent}")
            key = (record["clock_epoch"], record["source_sample_sequence"])
            if not record["valid"] or key == previous:
                continue
            previous = key
            stamp = record["sim_time_ns"] - round(record["freshness"]["age_s"] * 1e9)
            yield stamp, record["evidence"]


def marking_at(x, y, lines):
    """Match the route to a marked centerline, including spaces between dashes."""
    for style, points in lines:
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            dx, dy = bx - ax, by - ay
            t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)
            if 0 <= t <= 1 and math.hypot(x - ax - t * dx, y - ay - t * dy) < 0.02:
                return style
    return None


def world_route(scenario):
    """Convert vehicle-relative waypoints to the same frame as the road paint."""
    ox, oy, yaw = (scenario["start_pose"][k]["value"] for k in ("x", "y", "yaw"))
    c, s = math.cos(yaw), math.sin(yaw)
    for point in scenario["route"]["waypoints"]:
        x, y, heading = (point[k]["value"] for k in ("x", "y", "yaw"))
        yield ox + c * x - s * y, oy + s * x + c * y, yaw + heading


def divider_at(x, y, yaw):
    """The divider is half a lane to the driver's left."""
    return x - RIGHT_LANE_OFFSET * math.sin(yaw), y + RIGHT_LANE_OFFSET * math.cos(yaw)


def score(run_dir):
    route = list(world_route(yaml.safe_load(SCENARIO.read_text())))
    xs, ys, headings = zip(*route)
    lines = list(centerlines())
    distances = [0.0]
    segments = []
    length = 0
    for start, end in zip(route, route[1:]):
        length += math.dist(start[:2], end[:2])
        distances.append(length)
        turn = end[2] - start[2]
        shape = "straight"
        if turn:
            shape = "left" if turn > 0 else "right"
        segments.append((length, shape))

    odom = list(fresh_samples(run_dir / "evidence-odometry.jsonl"))
    if not odom:
        raise ValueError("No fresh odometry samples")
    times = [stamp for stamp, _ in odom]
    progress = [sample["route_progress_m"] for _, sample in odom]
    total = shape_hits = marked = marking_hits = 0
    for stamp, sample in fresh_samples(run_dir / "evidence-camera.jsonl"):
        if not times[0] <= stamp <= times[-1]:
            continue
        ahead = np.interp(stamp, times, progress) + 0.75
        shape = next((label for end, label in segments if ahead < end), "straight")
        # Continue along the final straight when the camera sees past the finish.
        x = np.interp(ahead, distances, xs) + max(0, ahead - length)
        y = np.interp(ahead, distances, ys)
        yaw = np.interp(ahead, distances, headings)
        marking = marking_at(*divider_at(x, y, yaw), lines)
        lane = sample["lane"]
        shape_hits += lane["shape"] == shape
        if marking is not None:
            marking_hits += lane["marking"] == marking
            marked += 1
        total += 1
    if not total:
        raise ValueError("No fresh camera frames overlap the odometry log")
    print(f"Route progress {max(progress):.2f} / {length:.2f} m")
    # Project each measured chassis position onto the local lateral axis.
    # Ignore any longitudinal overshoot when braking beyond the last point.
    poses = [sample["world_pose"] for _, sample in odom]
    dx = np.array([pose["x_m"] for pose in poses]) - np.interp(progress, distances, xs)
    dy = np.array([pose["y_m"] for pose in poses]) - np.interp(progress, distances, ys)
    heading = np.interp(progress, distances, headings)
    errors = np.abs(dy * np.cos(heading) - dx * np.sin(heading)) * 100
    print(f"Right-lane center error (cm) mean {errors.mean():.2f}, "
          f"p95 {np.percentile(errors, 95):.2f}, max {errors.max():.2f}")
    print(f"Shape matches {shape_hits}/{total} ({shape_hits/total:.1%})")
    if marked:
        print(f"Marking matches {marking_hits}/{marked} ({marking_hits/marked:.1%})")
    print(f"Samples on unmarked sections {total - marked}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path, help="Path to the lane circuit report.json")
    path = parser.parse_args().report
    report = json.loads(path.read_text())
    if report["scenario_id"] != "lane_circuit":
        parser.error("Expected a lane_circuit report")
    if report["source_identity"]["scenario_sha256"] != hashlib.sha256(SCENARIO.read_bytes()).hexdigest():
        parser.error("This report uses a different circuit layout. Score it with its original checkout.")
    for repeat in report["repeats"]:
        print(f"Run {repeat['run_id']}")
        score(path.parent.parent / repeat["run_id"])
