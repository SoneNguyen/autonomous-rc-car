"""Real-time front-camera detector for white zebra crosswalks (vach trang qua duong).

Uses inverse perspective mapping (bird's-eye view on the road plane) to turn
perspective road views into metric top-down grids where zebra crossing stripes
appear as periodic alternating white/dark bands across the driving lane.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np


class CrosswalkDetector:
    """Detect painted white zebra crosswalk stripes ahead of the RC car."""

    def __init__(
        self,
        *,
        horizontal_fov_rad: float = 1.2217304764,
        camera_height_m: float = 0.10,
        x_min_m: float = 0.22,
        x_max_m: float = 1.30,
        y_half_m: float = 0.30,
        bev_res_m: float = 0.01,
    ) -> None:
        self.horizontal_fov_rad = float(horizontal_fov_rad)
        self.camera_height_m = float(camera_height_m)
        self.x_min_m = float(x_min_m)
        self.x_max_m = float(x_max_m)
        self.y_half_m = float(y_half_m)
        self.bev_res_m = float(bev_res_m)
        self._cached_shape: tuple[int, int] | None = None
        self._map_x: np.ndarray | None = None
        self._map_y: np.ndarray | None = None
        self._bev_h = int(round((self.x_max_m - self.x_min_m) / self.bev_res_m))
        self._bev_w = int(round((2.0 * self.y_half_m) / self.bev_res_m))

    def _ensure_maps(self, height: int, width: int) -> None:
        if self._cached_shape == (height, width):
            return
        focal = (width / 2.0) / math.tan(self.horizontal_fov_rad / 2.0)
        cx, cy = width / 2.0, height / 2.0
        # Row 0 is farthest (x_max_m), row bev_h-1 is nearest (x_min_m).
        xs = np.linspace(self.x_max_m, self.x_min_m, self._bev_h, dtype=np.float32)
        # Col 0 is left (+y_half_m), col bev_w-1 is right (-y_half_m).
        ys = np.linspace(self.y_half_m, -self.y_half_m, self._bev_w, dtype=np.float32)
        xx, yy = np.meshgrid(xs, ys, indexing="ij")
        self._map_x = (cx - focal * (yy / xx)).astype(np.float32)
        self._map_y = (cy + focal * (self.camera_height_m / xx)).astype(np.float32)
        self._cached_shape = (height, width)

    def _project_point_to_image(
        self, x_fwd_m: float, y_left_m: float, width: int, height: int
    ) -> tuple[int, int]:
        focal = (width / 2.0) / math.tan(self.horizontal_fov_rad / 2.0)
        u = int(round(width / 2.0 - focal * (y_left_m / max(0.05, x_fwd_m))))
        v = int(round(height / 2.0 + focal * (self.camera_height_m / max(0.05, x_fwd_m))))
        return max(0, min(width - 1, u)), max(0, min(height - 1, v))

    def _white_paint_mask(self, bev_bgr: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
        sat = hsv[:, :, 1]
        val = hsv[:, :, 2]
        # White road paint has high luminance and low color saturation, and
        # stands clearly above the dark asphalt floor.
        median_v = float(np.median(val))
        thresh = max(135.0, min(200.0, median_v + 65.0))
        mask = (val >= thresh) & (sat <= 70)
        return (mask.astype(np.uint8)) * 255

    @staticmethod
    def _white_runs(row_bool: np.ndarray) -> list[tuple[int, int]]:
        """Return (start_col, end_col_exclusive) of True runs in a 1D boolean array."""
        runs: list[tuple[int, int]] = []
        in_run = False
        start = 0
        for idx, flag in enumerate(row_bool):
            if flag and not in_run:
                start = idx
                in_run = True
            elif not flag and in_run:
                runs.append((start, idx))
                in_run = False
        if in_run:
            runs.append((start, len(row_bool)))
        return runs

    def detect(self, image_bgr: np.ndarray) -> dict[str, Any]:
        """Analyze one front-camera BGR frame and return crosswalk detection evidence."""
        empty = {
            "detected": False,
            "confidence": 0.0,
            "stripe_count": 0,
            "distance_m": None,
            "bbox_px": None,
        }
        if image_bgr is None or image_bgr.size == 0 or image_bgr.ndim != 3:
            return empty

        height, width = image_bgr.shape[:2]
        self._ensure_maps(height, width)
        bev = cv2.remap(
            image_bgr,
            self._map_x,
            self._map_y,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0),
        )
        white = self._white_paint_mask(bev)
        # Keep only the central road corridor (|y| <= 0.24 m) so adjacent lanes don't interfere.
        margin_cols = max(0, int(round((self.y_half_m - 0.24) / self.bev_res_m)))
        c0, c1 = margin_cols, self._bev_w - margin_cols
        corridor = white[:, c0:c1] > 0

        # Identify BEV rows containing periodic zebra stripes across the lane.
        row_matches: list[tuple[int, int, int, int, float]] = []
        for r in range(self._bev_h):
            runs = self._white_runs(corridor[r])
            # Filter stripe-width runs (1..9 cm in BEV; 1cm/px).
            stripes = [(a, b) for a, b in runs if 1 <= (b - a) <= 9]
            if len(stripes) < 3:
                continue
            # Group consecutive stripes with regular crosswalk spacing (4..12 cm center-to-center).
            best_group: list[tuple[int, int]] = []
            current = [stripes[0]]
            for s_prev, s_curr in zip(stripes, stripes[1:]):
                gap = s_curr[0] - s_prev[1]
                c_prev = 0.5 * (s_prev[0] + s_prev[1])
                c_curr = 0.5 * (s_curr[0] + s_curr[1])
                pitch = c_curr - c_prev
                if 1 <= gap <= 9 and 4.0 <= pitch <= 13.0:
                    current.append(s_curr)
                else:
                    if len(current) > len(best_group):
                        best_group = current
                    current = [s_curr]
            if len(current) > len(best_group):
                best_group = current

            if len(best_group) >= 4:
                centers = [0.5 * (a + b) for a, b in best_group]
                pitches = np.diff(centers)
                regularity = 1.0 - min(1.0, float(np.std(pitches)) / 3.5)
                if regularity >= 0.35:
                    row_matches.append((
                        r,
                        len(best_group),
                        c0 + best_group[0][0],
                        c0 + best_group[-1][1],
                        regularity,
                    ))

        if len(row_matches) < 7:
            return empty

        # Find the longest nearly-contiguous longitudinal band of matching rows (allows 2px gaps).
        bands: list[list[tuple[int, int, int, int, float]]] = []
        band = [row_matches[0]]
        for item in row_matches[1:]:
            if item[0] - band[-1][0] <= 3:
                band.append(item)
            else:
                bands.append(band)
                band = [item]
        bands.append(band)
        best_band = max(bands, key=len)

        # Require at least 8 cm of longitudinal zebra depth so single thin stop bars never trigger.
        depth_rows = best_band[-1][0] - best_band[0][0] + 1
        if len(best_band) < 7 or depth_rows < 8:
            return empty

        r_far = best_band[0][0]
        r_near = best_band[-1][0]
        x_far_m = self.x_max_m - r_far * self.bev_res_m
        x_near_m = self.x_max_m - r_near * self.bev_res_m
        col_left = int(np.median([m[2] for m in best_band]))
        col_right = int(np.median([m[3] for m in best_band]))
        y_left_m = self.y_half_m - col_left * self.bev_res_m
        y_right_m = self.y_half_m - col_right * self.bev_res_m
        stripe_count = int(round(float(np.median([m[1] for m in best_band]))))
        mean_reg = float(np.mean([m[4] for m in best_band]))
        depth_score = min(1.0, len(best_band) / 18.0)
        stripe_score = min(1.0, stripe_count / 5.0)
        confidence = max(0.0, min(1.0, 0.45 * depth_score + 0.35 * stripe_score + 0.20 * mean_reg))

        # Project the 4 BEV corners back into the original camera image for visualization.
        corners_img = [
            self._project_point_to_image(x_near_m, y_left_m, width, height),
            self._project_point_to_image(x_near_m, y_right_m, width, height),
            self._project_point_to_image(x_far_m, y_left_m, width, height),
            self._project_point_to_image(x_far_m, y_right_m, width, height),
        ]
        u0 = min(p[0] for p in corners_img)
        v0 = min(p[1] for p in corners_img)
        u1 = max(p[0] for p in corners_img)
        v1 = max(p[1] for p in corners_img)

        return {
            "detected": True,
            "confidence": round(confidence, 3),
            "stripe_count": stripe_count,
            "distance_m": round(max(0.0, float(x_near_m)), 3),
            "bbox_px": [u0, v0, u1, v1],
        }
