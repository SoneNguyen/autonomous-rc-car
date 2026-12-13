"""Image-only recognition of the indoor circuit's shape and center paint."""

from pathlib import Path

import cv2
import numpy as np


SHAPES = ("straight", "left", "right")
MARKINGS = ("solid", "dashed")
MODEL_NAMES = ("shape", "marking")


def features(road):
    """Pool paint locations and gaps from the 160 x 50 road crop."""
    paint = (road > 130).astype(np.float32)
    grid = cv2.resize(paint, (16, 10), interpolation=cv2.INTER_AREA)
    # From the right lane the divider is left of the optical axis. Ignore
    # the continuous right edge when measuring gaps between dashes.
    empty = ~paint[:, :80].any(axis=1)
    gaps = [empty[start:].mean() for start in (10, 15, 20, 25)]
    return np.concatenate((grid.ravel(), gaps)).astype(np.float32)


class LaneModel:
    def __init__(self, directory):
        self.models = [
            cv2.ml.RTrees_load(str(Path(directory) / f"{name}.xml.gz"))
            for name in MODEL_NAMES
        ]

    def classify(self, image_bgr):
        frame = cv2.resize(image_bgr, (160, 120), interpolation=cv2.INTER_AREA)
        road = cv2.cvtColor(frame[70:], cv2.COLOR_BGR2GRAY)
        if np.count_nonzero(road > 130) < 25:
            return {"shape": "unknown", "marking": "unknown"}
        sample = features(road)[None, :]
        shape, marking = (int(model.predict(sample)[0]) for model in self.models)
        return {"shape": SHAPES[shape], "marking": MARKINGS[marking]}
