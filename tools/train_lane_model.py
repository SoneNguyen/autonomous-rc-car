#!/usr/bin/env python3
"""Train two OpenCV random forests on synthetic front-camera road views."""

from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/car_decision"))
from car_decision.lane_model import MARKINGS, MODEL_NAMES, SHAPES, features
from lane_circuit import LANE_WIDTH, RIGHT_LANE_OFFSET


def render_road(rng, shape, marking):
    """Intersect rays below the horizon with the floor and paint in metres.

    shape: 0=straight, 1=left, 2=right
    marking: 0=solid, 1=crosswalk
    """
    focal = 80 / np.tan(np.deg2rad(50))
    height = rng.uniform(0.155, 0.175)
    forward = focal * height / (np.arange(10.5, 60.5)[:, None] + rng.uniform(-1, 1))
    lateral = (79.5 - np.arange(160)) * forward / focal
    yaw = rng.uniform(-0.10, 0.10)
    offset = -RIGHT_LANE_OFFSET + rng.uniform(-0.055, 0.055)
    x = forward * np.cos(yaw) - lateral * np.sin(yaw)
    y = lateral * np.cos(yaw) + forward * np.sin(yaw) + offset

    half_width = rng.uniform(0.014, 0.020)

    if shape in (1, 2):
        # Curved lane (left or right).
        radius = rng.uniform(1.0, 1.7)
        y = y * (1 if shape == 1 else -1) + rng.uniform(0, 0.08)
        distance = np.hypot(x, radius - y) - radius
        progress = radius * np.arctan2(x, radius - y)
        edges = np.abs(np.abs(distance) - LANE_WIDTH) < half_width
        center = np.abs(distance) < half_width
    else:
        distance, progress = y, x
        edges = np.abs(np.abs(distance) - LANE_WIDTH) < half_width
        center = np.abs(distance) < half_width

    if marking == 1:
        # Zebra crosswalk across the lane.
        cw_x = rng.uniform(0.55, 0.95)
        cw_len = rng.uniform(0.18, 0.26)
        in_cw_x = (x >= cw_x) & (x <= cw_x + cw_len)
        stripe_period = rng.uniform(0.09, 0.12)
        zebra = in_cw_x & (np.abs(y) < LANE_WIDTH * 0.95) & (((y + 1.0) % stripe_period) < stripe_period * 0.5)
        edges = edges | zebra

    return np.where(center | edges, 220, 45).astype(np.uint8)


def dataset(seed, repeats):
    rng = np.random.default_rng(seed)
    labels = np.array(
        [(s, m) for s in range(len(SHAPES)) for m in range(len(MARKINGS))] * repeats,
        np.int32,
    )
    samples = np.stack([features(render_road(rng, s, m)) for s, m in labels])
    return samples, labels


def main():
    output = ROOT / "artifacts/obstacle-course/lane-model"
    output.mkdir(parents=True, exist_ok=True)
    cv2.setRNGSeed(87002)
    train, labels = dataset(87002, 300)
    test, expected = dataset(87003, 80)
    for column, name in enumerate(MODEL_NAMES):
        model = cv2.ml.RTrees_create()
        model.setMaxDepth(14)
        model.setMinSampleCount(4)
        model.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, 80, 0))
        model.train(train, cv2.ml.ROW_SAMPLE, labels[:, column].copy())
        model.save(str(output / f"{name}.xml.gz"))
        predicted = model.predict(test)[1].ravel()
        accuracy = np.mean(predicted == expected[:, column])
        print(f"{name} accuracy on {len(test)} held-out synthetic frames = {accuracy:.1%}")


if __name__ == "__main__":
    main()
