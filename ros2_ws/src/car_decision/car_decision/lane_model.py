"""AI + Computer Vision lane, midpoint, crosswalk, and intersection perception."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np


SHAPES = ("straight", "left", "right")
MARKINGS = ("solid", "crosswalk")
MODEL_NAMES = ("shape", "marking")

ROI_TOP = 70
ROI_HEIGHT = 50
IMG_WIDTH = 160
IMG_HEIGHT = 120
OPTICAL_CENTER_X = (IMG_WIDTH - 1) / 2.0
RIGHT_LANE_BIAS_PX = 6.0
TARGET_CENTER_X = OPTICAL_CENTER_X - RIGHT_LANE_BIAS_PX


def _white_lane_mask(road_bgr_or_gray: np.ndarray) -> np.ndarray:
    """Segment white road markings while rejecting colored scenery."""
    if road_bgr_or_gray.ndim == 2:
        gray = road_bgr_or_gray
        sat_ok = np.ones_like(gray, dtype=bool)
    else:
        gray = cv2.cvtColor(road_bgr_or_gray, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(road_bgr_or_gray, cv2.COLOR_BGR2HSV)
        sat_ok = hsv[:, :, 1] < 85

    # Combine global brightness with local top-hat contrast for lighting robustness.
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (15, 5))
    tophat = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel)
    bright = (gray > 130) | ((gray > 105) & (tophat > 35))
    return (bright & sat_ok).astype(np.uint8)


def _filter_horizontal_lines(paint_mask: np.ndarray) -> tuple[np.ndarray, int]:
    """Remove wide horizontal bars (e.g. stop lines) while keeping lane lines.

    Returns (longitudinal_mask, horizontal_line_rows).
    """
    longitudinal = paint_mask.copy()
    horizontal_rows = 0
    for row in range(paint_mask.shape[0]):
        dy = 10.5 + row
        max_stripe_px = max(14, int(0.45 * dy + 8))
        row_pixels = paint_mask[row]
        if not np.any(row_pixels):
            continue
        padded = np.pad(row_pixels, (1, 1), constant_values=0)
        diffs = np.diff(padded.astype(np.int8))
        starts = np.where(diffs == 1)[0]
        ends = np.where(diffs == -1)[0]
        for start, end in zip(starts, ends):
            if (end - start) > max_stripe_px:
                longitudinal[row, start:end] = 0
                horizontal_rows += 1
    return longitudinal, horizontal_rows


def _detect_crosswalk(paint_mask: np.ndarray) -> bool:
    """Detect zebra crosswalks via repeated alternating lateral white bars."""
    central = paint_mask[:, 20:140]
    zebra_rows = 0
    for row in range(central.shape[0]):
        line = central[row]
        if float(np.mean(line)) < 0.20:
            continue
        padded = np.pad(line, (1, 1), constant_values=0)
        transitions = int(np.count_nonzero(np.diff(padded.astype(np.int8)) == 1))
        if transitions >= 4:
            zebra_rows += 1
    return zebra_rows >= 3


def _band_clusters(band: np.ndarray, min_pixels: int = 3) -> list[float]:
    """Return x-centroids of distinct white clusters in a horizontal band."""
    col_sum = band.sum(axis=0).astype(np.float32)
    active = col_sum >= 1.0
    if not np.any(active):
        return []
    padded = np.pad(active.astype(np.int8), (1, 1), constant_values=0)
    diffs = np.diff(padded)
    starts = np.where(diffs == 1)[0]
    ends = np.where(diffs == -1)[0]
    centroids: list[float] = []
    for start, end in zip(starts, ends):
        mass = float(col_sum[start:end].sum())
        if mass < min_pixels:
            continue
        xs = np.arange(start, end, dtype=np.float32)
        centroids.append(float(np.dot(xs, col_sum[start:end]) / mass))
    return centroids


def _pick_rightmost_lane_pair(
    clusters: list[float], expected_w: float
) -> tuple[float, float] | None:
    """Pick the rightmost pair (lx, rx) whose width matches a single lane."""
    min_w = max(20.0, 0.55 * expected_w)
    max_w = min(145.0, 1.45 * expected_w)
    best: tuple[float, float] | None = None
    best_mid = -1.0
    for i, lx in enumerate(clusters):
        for rx in clusters[i + 1 :]:
            w = rx - lx
            if min_w <= w <= max_w:
                mid = 0.5 * (lx + rx)
                if mid > best_mid:
                    best_mid = mid
                    best = (lx, rx)
    return best
def _pick_nearest(clusters: list[float], target: float, max_dist: float) -> float | None:
    best = None
    best_dist = max_dist
    for cx in clusters:
        d = abs(cx - target)
        if d <= best_dist:
            best_dist = d
            best = cx
    return best


def _expected_lane_width_px(y_img: float, scale_hint: float | None = None) -> float:
    """Expected pixel width of one lane at image row `y_img` (0=top, 119=bottom)."""
    dy = max(6.0, y_img - 59.5)
    if scale_hint is not None and scale_hint > 0:
        return float(np.clip(scale_hint * dy, 22.0, 140.0))
    return float(np.clip(1.56 * dy, 22.0, 140.0))


def detect_lane_geometry(image_bgr: np.ndarray) -> dict[str, Any]:
    """Extract lane boundaries, POV midpoint offset, crosswalk, and horizontal-line info."""
    frame = cv2.resize(image_bgr, (IMG_WIDTH, IMG_HEIGHT), interpolation=cv2.INTER_AREA)
    gray_full = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    paint_full = _white_lane_mask(frame)
    crosswalk = _detect_crosswalk(paint_full[ROI_TOP:])
    longitudinal_full, horizontal_rows = _filter_horizontal_lines(paint_full)

    # Track from lower road bands upward into curves (10-px bands from y=105 down to y=5).
    band_edges = [(y, y + 10) for y in range(105, 0, -10)]
    left_track: list[tuple[float, float]] = []
    right_track: list[tuple[float, float]] = []
    prev_left: float | None = None
    prev_right: float | None = None

    for y0, y1 in band_edges:
        y_mid = 0.5 * (y0 + y1 - 1)
        # Stop extending into upper image if it is bright sky rather than dark asphalt.
        if y0 < 60 and float(np.median(gray_full[y0:y1, 45:115])) > 125.0:
            break

        clusters = _band_clusters(longitudinal_full[y0:y1], min_pixels=3)
        if not clusters or len(clusters) >= 4:
            continue

        lx: float | None = None
        rx: float | None = None
        expected_w = _expected_lane_width_px(y_mid, None)
        if prev_left is None and prev_right is None:
            # When 2 lanes (3+ lines) are visible, always lock onto the rightmost lane.
            pair = _pick_rightmost_lane_pair(clusters, expected_w)
            if pair is not None:
                lx, rx = pair
            else:
                left_cands = [c for c in clusters if 1.0 <= c < 78.0]
                right_cands = [c for c in clusters if 82.0 <= c <= 158.0]
                lx = left_cands[-1] if left_cands else None
                rx = right_cands[0] if right_cands else None
        else:
            if len(clusters) >= 3:
                pair = _pick_rightmost_lane_pair(clusters, expected_w)
                if pair is not None and (
                    prev_right is None or abs(pair[1] - prev_right) <= 36.0
                ):
                    lx, rx = pair
            if lx is None and rx is None:
                if prev_left is not None:
                    lx = _pick_nearest(clusters, prev_left, 36.0)
                else:
                    left_cands = [c for c in clusters if 1.0 <= c < min(78.0, prev_right - 30.0 if prev_right is not None else 78.0)]
                    lx = left_cands[-1] if left_cands else None
                if prev_right is not None:
                    rx = _pick_nearest(clusters, prev_right, 36.0)
                else:
                    right_cands = [c for c in clusters if max(82.0, prev_left + 30.0 if prev_left is not None else 82.0) < c <= 158.0]
                    rx = right_cands[0] if right_cands else None

        # Reject collapsed detections where both sides lock onto the same line.
        if lx is not None and rx is not None and (rx - lx) < 20.0:
            if abs(lx - OPTICAL_CENTER_X) < abs(rx - OPTICAL_CENTER_X):
                rx = None
            else:
                lx = None

        if lx is not None:
            left_track.append((y_mid, lx))
            prev_left = lx
        if rx is not None:
            right_track.append((y_mid, rx))
            prev_right = rx

    # Estimate observed lane-width scale when both boundaries are seen together.
    width_scales = []
    left_by_y = dict(left_track)
    right_by_y = dict(right_track)
    for y_mid, lx in left_by_y.items():
        if y_mid in right_by_y:
            w = right_by_y[y_mid] - lx
            if 20.0 <= w <= 145.0:
                width_scales.append(w / max(6.0, y_mid - 59.5))
    scale_hint = float(np.median(width_scales)) if width_scales else None

    # Compute midpoint at each tracked row (sorted far -> near).
    midpoints: list[tuple[float, float, float]] = []
    all_ys = sorted(set(left_by_y) | set(right_by_y))
    for y_mid in all_ys:
        lx = left_by_y.get(y_mid)
        rx = right_by_y.get(y_mid)
        expected_w = _expected_lane_width_px(y_mid, scale_hint)
        if lx is not None and rx is not None:
            midpoints.append((y_mid, 0.5 * (lx + rx), 1.0))
        elif rx is not None:
            midpoints.append((y_mid, rx - 0.5 * expected_w, 0.7))
        elif lx is not None:
            midpoints.append((y_mid, lx + 0.5 * expected_w, 0.7))

    if not midpoints:
        return {
            "detected": False,
            "midpoint_x_px": OPTICAL_CENTER_X,
            "midpoint_offset_norm": 0.0,
            "heading_error_rad": 0.0,
            "confidence": 0.0,
            "left_x_px": None,
            "right_x_px": None,
            "crosswalk_detected": crosswalk,
            "horizontal_line_detected": horizontal_rows >= 2,
            "continuous_rails": False,
            "curve_dx_px": 0.0,
        }

    # Lookahead midpoint: weight toward far tracked bands so curves are anticipated early.
    confident_midpoints = [m for m in midpoints if m[2] >= 0.99]
    curve_pts = confident_midpoints if len(confident_midpoints) >= 2 else midpoints
    y_min, y_max = curve_pts[0][0], curve_pts[-1][0]
    look_target_y = y_min + 0.55 * (y_max - y_min)
    weights = np.array([conf * np.exp(-0.5 * ((y - look_target_y) / 18.0) ** 2) for y, _, conf in midpoints])
    xs = np.array([mx for _, mx, _ in midpoints])
    midpoint_x = float(np.dot(weights, xs) / max(1e-6, float(weights.sum())))
    offset_norm = float(np.clip((TARGET_CENTER_X - midpoint_x) / (IMG_WIDTH / 2.0), -1.0, 1.0))

    # Heading error from near vs. far midpoint slope (positive = curve goes left, negative = right).
    heading_error_rad = 0.0
    curve_dx_px = 0.0
    if len(curve_pts) >= 2:
        far_y, far_x, _ = curve_pts[0]
        near_y, near_x, _ = curve_pts[-1]
        curve_dx_px = float(far_x - near_x)
        if near_y - far_y >= 8.0:
            heading_error_rad = float(np.arctan2(near_x - far_x, near_y - far_y))

    both_count = sum(1 for y in all_ys if y in left_by_y and y in right_by_y)
    continuous_rails = both_count >= 3 and (y_max - y_min) >= 35.0

    target_y = min(all_ys, key=lambda y: abs(y - look_target_y))
    return {
        "detected": True,
        "midpoint_x_px": round(midpoint_x, 2),
        "midpoint_offset_norm": round(offset_norm, 4),
        "heading_error_rad": round(heading_error_rad, 4),
        "confidence": round(float(max(c for _, _, c in midpoints)), 2),
        "left_x_px": round(left_by_y[target_y], 2) if target_y in left_by_y else None,
        "right_x_px": round(right_by_y[target_y], 2) if target_y in right_by_y else None,
        "crosswalk_detected": crosswalk,
        "horizontal_line_detected": horizontal_rows >= 2,
        "continuous_rails": continuous_rails,
        "curve_dx_px": round(curve_dx_px, 2),
    }


def features(road: np.ndarray) -> np.ndarray:
    """Extract spatial, horizontal/crosswalk, and dash-gap features from 160x50 road crop."""
    paint = (road > 130).astype(np.float32)
    grid = cv2.resize(paint, (16, 10), interpolation=cv2.INTER_AREA)

    # Extra features for AI intersection and crosswalk discrimination:
    # 1) Lateral-edge openness in upper left/right quadrants (intersections open sideways).
    upper_left = float(paint[:25, :35].mean())
    upper_right = float(paint[:25, 125:].mean())
    upper_center = float(paint[:20, 50:110].mean())
    # 2) Horizontal-bar & zebra-transition density across rows.
    longitudinal, h_rows = _filter_horizontal_lines(paint.astype(np.uint8))
    h_density = float(h_rows) / float(ROI_HEIGHT)
    zebra_score = 1.0 if _detect_crosswalk(paint.astype(np.uint8)) else 0.0
    # 3) Longitudinal balance left vs right.
    left_long = float(longitudinal[:, :80].mean())
    right_long = float(longitudinal[:, 80:].mean())

    # Keep the 4 dash-gap features at the end so features(solid)[-1] < features(dashed)[-1].
    empty = ~(paint[:, :80] > 0.5).any(axis=1)
    gaps = [float(empty[start:].mean()) for start in (25, 20, 10, 0)]
    return np.concatenate((
        grid.ravel(),
        [upper_left, upper_right, upper_center, h_density, zebra_score, left_long, right_long],
        gaps,
    )).astype(np.float32)


class LaneModel:
    """Hybrid AI (RTrees) + Computer Vision (lane midpoint & geometry) detector."""

    def __init__(self, directory: str | Path) -> None:
        self.models = [
            cv2.ml.RTrees_load(str(Path(directory) / f"{name}.xml.gz"))
            for name in MODEL_NAMES
        ]

    def classify(self, image_bgr: np.ndarray) -> dict[str, str]:
        """Classify road shape and marking style using the trained AI models."""
        frame = cv2.resize(image_bgr, (IMG_WIDTH, IMG_HEIGHT), interpolation=cv2.INTER_AREA)
        road = cv2.cvtColor(frame[ROI_TOP:], cv2.COLOR_BGR2GRAY)
        if np.count_nonzero(road > 130) < 25:
            return {"shape": "unknown", "marking": "unknown"}
        sample = features(road)[None, :]
        shape_idx, marking_idx = (int(model.predict(sample)[0]) for model in self.models)
        shape = SHAPES[shape_idx] if 0 <= shape_idx < len(SHAPES) else "unknown"
        marking = MARKINGS[marking_idx] if 0 <= marking_idx < len(MARKINGS) else "unknown"
        return {"shape": shape, "marking": marking}

    def analyze(self, image_bgr: np.ndarray) -> dict[str, Any]:
        """Run both AI classification and CV lane-midpoint / intersection analysis."""
        ai = self.classify(image_bgr)
        geom = detect_lane_geometry(image_bgr)
        # Fuse AI + CV: when continuous rails are tracked, reinforce curve direction.
        if geom.get("continuous_rails"):
            dx = float(geom.get("curve_dx_px", 0.0))
            if dx > 10.0:
                ai["shape"] = "right"
            elif dx < -10.0:
                ai["shape"] = "left"
            else:
                ai["shape"] = "straight"
        if geom["crosswalk_detected"]:
            ai["marking"] = "crosswalk"
        return {**ai, **geom}
