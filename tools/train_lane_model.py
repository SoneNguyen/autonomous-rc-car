#!/usr/bin/env python3
"""Train two OpenCV random forests on synthetic front-camera road views."""

from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/car_decision"))
from car_decision.lane_model import MODEL_NAMES, features
from lane_circuit import LANE_WIDTH, RIGHT_LANE_OFFSET


def render_road(rng, shape, marking):
    """Intersect rays below the horizon with the floor and paint in metres."""
    focal = 80 / np.tan(np.deg2rad(35))
    height = rng.uniform(0.155, 0.175)
    forward = focal * height / (np.arange(10.5, 60.5)[:, None] + rng.uniform(-1, 1))
    lateral = (79.5 - np.arange(160)) * forward / focal
    yaw = rng.uniform(-0.10, 0.10)
    offset = -RIGHT_LANE_OFFSET + rng.uniform(-0.055, 0.055)
    x = forward * np.cos(yaw) - lateral * np.sin(yaw)
    y = lateral * np.cos(yaw) + forward * np.sin(yaw) + offset
    if shape:
        # Mirror the bend, including the camera's displacement inside the turn.
        radius = rng.uniform(1.0, 1.7)
        y = y * (1 if shape == 1 else -1) + rng.uniform(0, 0.08)
        distance = np.hypot(x, radius - y) - radius
        progress = radius * np.arctan2(x, radius - y)
    else:
        distance, progress = y, x

    half_width = rng.uniform(0.014, 0.020)
    edges = np.abs(np.abs(distance) - LANE_WIDTH) < half_width
    center = np.abs(distance) < half_width
    if marking:
        period = rng.uniform(0.43, 0.53)
        center &= (progress + rng.uniform(0, period)) % period < period * 0.5
    return np.where(center | edges, 220, 45).astype(np.uint8)


def dataset(seed, repeats):
    rng = np.random.default_rng(seed)
    labels = np.array([(s, m) for s in range(3) for m in range(2)] * repeats, np.int32)
    samples = np.stack([features(render_road(rng, s, m)) for s, m in labels])
    return samples, labels


def main():
    output = ROOT / "artifacts/obstacle-course/lane-model"
    output.mkdir(parents=True, exist_ok=True)
    cv2.setRNGSeed(87002)
    train, labels = dataset(87002, 400)
    test, expected = dataset(87003, 100)
    for column, name in enumerate(MODEL_NAMES):
        model = cv2.ml.RTrees_create()
        model.setMaxDepth(12)
        model.setMinSampleCount(4)
        model.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, 60, 0))
        model.train(train, cv2.ml.ROW_SAMPLE, labels[:, column].copy())
        model.save(str(output / f"{name}.xml.gz"))
        predicted = model.predict(test)[1].ravel()
        accuracy = np.mean(predicted == expected[:, column])
        print(f"{name} accuracy on {len(test)} held-out synthetic frames = {accuracy:.1%}")


if __name__ == "__main__":
    main()
