#!/usr/bin/env python3
"""Procedural BFMC-scale random track (.obj) generator with white crosswalks."""

from __future__ import annotations

import math
from pathlib import Path
import random
from typing import Any


LANE_WIDTH_M = 0.40
LINE_WIDTH_M = 0.026
PAINT_Z_M = 0.0015


def _sample_arc(
    cx: float,
    cy: float,
    radius: float,
    start_deg: float,
    end_deg: float,
    step_deg: float = 4.0,
) -> list[tuple[float, float]]:
    steps = max(2, int(math.ceil(abs(end_deg - start_deg) / step_deg)))
    pts = []
    for i in range(steps + 1):
        ang = math.radians(start_deg + (end_deg - start_deg) * i / steps)
        pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))
    return pts


def _rounded_rect_loop(
    half_w: float,
    half_h: float,
    corner_r: float,
) -> list[tuple[float, float]]:
    r = min(corner_r, half_w - 0.15, half_h - 0.15)
    pts: list[tuple[float, float]] = []
    pts.extend(_sample_arc(half_w - r, -half_h + r, r, -90, 0))
    pts.extend(_sample_arc(half_w - r, half_h - r, r, 0, 90)[1:])
    pts.extend(_sample_arc(-half_w + r, half_h - r, r, 90, 180)[1:])
    pts.extend(_sample_arc(-half_w + r, -half_h + r, r, 180, 270)[1:])
    pts.append(pts[0])
    return pts


def _offset_closed_polyline(
    pts: list[tuple[float, float]],
    offset_m: float,
) -> list[tuple[float, float]]:
    """Offset a CCW closed polyline outward (+offset) or inward (-offset)."""
    base = pts[:-1] if len(pts) > 1 and math.dist(pts[0], pts[-1]) < 1e-6 else list(pts)
    n = len(base)
    out = []
    for i in range(n):
        p_prev = base[(i - 1) % n]
        p_curr = base[i]
        p_next = base[(i + 1) % n]
        dx1, dy1 = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
        dx2, dy2 = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
        l1 = max(1e-9, math.hypot(dx1, dy1))
        l2 = max(1e-9, math.hypot(dx2, dy2))
        # Outward normal for CCW loop is (dy, -dx).
        n1x, n1y = dy1 / l1, -dx1 / l1
        n2x, n2y = dy2 / l2, -dx2 / l2
        nx, ny = n1x + n2x, n1y + n2y
        nlen = math.hypot(nx, ny)
        if nlen < 1e-6:
            nx, ny = n1x, n1y
        else:
            nx, ny = nx / nlen, ny / nlen
            denom = max(0.5, nx * n1x + ny * n1y)
            nx, ny = nx / denom, ny / denom
        out.append((p_curr[0] + offset_m * nx, p_curr[1] + offset_m * ny))
    out.append(out[0])
    return out


class _ObjBuilder:
    def __init__(self) -> None:
        self.lines: list[str] = [
            "# Procedurally generated random BFMC-style track markings",
            "vn 0 0 1",
        ]
        self._vcount = 0

    def add_quad(
        self,
        a: tuple[float, float],
        b: tuple[float, float],
        width: float = LINE_WIDTH_M,
    ) -> None:
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-5:
            return
        nx, ny = -dy / length * (width / 2.0), dx / length * (width / 2.0)
        v = self._vcount + 1
        for px, py in (
            (a[0] - nx, a[1] - ny),
            (b[0] - nx, b[1] - ny),
            (b[0] + nx, b[1] + ny),
            (a[0] + nx, a[1] + ny),
        ):
            self.lines.append(f"v {px:.5f} {py:.5f} {PAINT_Z_M:.4f}")
        self.lines.append(f"f {v}//1 {v + 1}//1 {v + 2}//1")
        self.lines.append(f"f {v}//1 {v + 2}//1 {v + 3}//1")
        self._vcount += 4

    def add_polyline(
        self,
        pts: list[tuple[float, float]],
        width: float = LINE_WIDTH_M,
        *,
        dashed: bool = False,
        dash_len: float = 0.10,
        gap_len: float = 0.09,
    ) -> None:
        period = dash_len + gap_len
        dist_acc = 0.0
        for a, b in zip(pts, pts[1:]):
            seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
            if seg_len < 1e-5:
                continue
            if not dashed:
                self.add_quad(a, b, width=width)
                continue
            ux, uy = (b[0] - a[0]) / seg_len, (b[1] - a[1]) / seg_len
            start_i = int(dist_acc / period)
            end_i = int(math.ceil((dist_acc + seg_len) / period))
            for k in range(start_i, end_i):
                s0 = max(0.0, k * period - dist_acc)
                s1 = min(seg_len, k * period + dash_len - dist_acc)
                if s1 - s0 > 0.015:
                    p0 = (a[0] + ux * s0, a[1] + uy * s0)
                    p1 = (a[0] + ux * s1, a[1] + uy * s1)
                    self.add_quad(p0, p1, width=width)
            dist_acc += seg_len

    def add_crosswalk(
        self,
        center: tuple[float, float],
        heading_rad: float,
        *,
        lane_width: float = LANE_WIDTH_M,
        stripe_count: int = 5,
        stripe_length: float = 0.36,
        stripe_width: float = 0.028,
        include_stop_bar: bool = True,
    ) -> dict[str, Any]:
        """Add parallel zebra stripes aligned along heading_rad across the lane."""
        cx, cy = center
        ux, uy = math.cos(heading_rad), math.sin(heading_rad)
        nx, ny = -uy, ux
        usable_w = lane_width - 0.13
        spacing = usable_w / max(1, stripe_count - 1)
        for i in range(stripe_count):
            lat = -usable_w / 2.0 + i * spacing
            p0 = (
                cx + lat * nx - (stripe_length / 2.0) * ux,
                cy + lat * ny - (stripe_length / 2.0) * uy,
            )
            p1 = (
                cx + lat * nx + (stripe_length / 2.0) * ux,
                cy + lat * ny + (stripe_length / 2.0) * uy,
            )
            self.add_quad(p0, p1, width=stripe_width)
        if include_stop_bar:
            bar_offset = stripe_length / 2.0 + 0.055
            s0 = (
                cx + bar_offset * ux - (lane_width / 2.0 - 0.01) * nx,
                cy + bar_offset * uy - (lane_width / 2.0 - 0.01) * ny,
            )
            s1 = (
                cx + bar_offset * ux + (lane_width / 2.0 - 0.01) * nx,
                cy + bar_offset * uy + (lane_width / 2.0 - 0.01) * ny,
            )
            self.add_quad(s0, s1, width=0.028)
        return {
            "center_x": cx,
            "center_y": cy,
            "heading_rad": heading_rad,
            "stripe_count": stripe_count,
        }

    def text(self) -> str:
        return "\n".join(self.lines) + "\n"


def _rotate_translate(
    pts: list[tuple[float, float]],
    angle_rad: float,
    tx: float = 0.0,
    ty: float = 0.0,
) -> list[tuple[float, float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [(c * x - s * y + tx, s * x + c * y + ty) for x, y in pts]


def _erase_gaps(
    pts: list[tuple[float, float]],
    gap_centers: list[tuple[float, float, float]],
) -> list[list[tuple[float, float]]]:
    """Split a polyline, removing vertices inside circular gap zones (gx, gy, r)."""
    if not gap_centers:
        return [pts]
    pieces: list[list[tuple[float, float]]] = []
    current: list[tuple[float, float]] = []
    for p in pts:
        blocked = any(math.hypot(p[0] - gx, p[1] - gy) < gr for gx, gy, gr in gap_centers)
        if blocked:
            if len(current) >= 2:
                pieces.append(current)
            current = []
        else:
            current.append(p)
    if len(current) >= 2:
        pieces.append(current)
    return pieces


def _densify(pts: list[tuple[float, float]], step: float = 0.04) -> list[tuple[float, float]]:
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return out


def generate_random_track_obj(
    output_path: Path,
    *,
    seed: int,
    topology: str | None = None,
) -> dict[str, Any]:
    """Generate a random BFMC-scale track .obj mesh with lanes & white crosswalks.

    The track fits inside the 6.8m x 6.4m track surface (within [-3.05, 3.05] x
    [-2.85, 2.85]), uses ~0.40m lane width matching the physical RC car, and
    places 1-2 white zebra crosswalks along straight sections.
    """
    rng = random.Random(int(seed))
    topologies = ("dual_loop_cross", "stadium_dual_lane", "chicane_loop")
    chosen = topology if topology in topologies else rng.choice(topologies)
    builder = _ObjBuilder()
    expected_crosswalks: list[dict[str, Any]] = []

    half_lane = LANE_WIDTH_M / 2.0  # 0.20 m

    if chosen == "dual_loop_cross":
        # Rounded rectangle outer loop with an internal cross-street + dashed divider.
        hw = rng.uniform(2.35, 2.75)
        hh = rng.uniform(2.15, 2.55)
        cr = rng.uniform(0.85, 1.15)
        cross_y = rng.uniform(-0.25, 0.25)
        center_loop = _rounded_rect_loop(hw, hh, cr)
        outer = _densify(_offset_closed_polyline(center_loop, +half_lane))
        inner = _densify(_offset_closed_polyline(center_loop, -half_lane))

        # Open T-junction gaps on the inner loop at left & right of cross_y.
        gap_r = 0.44
        gaps = [
            (-(hw - half_lane), cross_y, gap_r),
            (+(hw - half_lane), cross_y, gap_r),
        ]
        builder.add_polyline(outer)
        for seg in _erase_gaps(inner, gaps):
            builder.add_polyline(seg)

        # Two-lane cross street across the middle (dashed centerline, solid borders).
        x_left = -(hw - half_lane) + 0.02
        x_right = +(hw - half_lane) - 0.02
        builder.add_polyline([(x_left, cross_y + LANE_WIDTH_M), (x_right, cross_y + LANE_WIDTH_M)])
        builder.add_polyline([(x_left, cross_y - LANE_WIDTH_M), (x_right, cross_y - LANE_WIDTH_M)])
        builder.add_polyline(
            [(x_left + 0.25, cross_y), (x_right - 0.25, cross_y)],
            dashed=True,
        )

        # Crosswalk on bottom straight + second crosswalk on top straight.
        cw_x1 = rng.uniform(-0.7, 0.7)
        expected_crosswalks.append(builder.add_crosswalk((cw_x1, -hh), 0.0))
        cw_x2 = rng.uniform(-0.7, 0.7)
        expected_crosswalks.append(builder.add_crosswalk((cw_x2, +hh), math.pi))

    elif chosen == "stadium_dual_lane":
        # Stadium oval with a second parallel inner lane on top & bottom + crosswalks.
        hw = rng.uniform(2.35, 2.70)
        hh = rng.uniform(1.85, 2.35)
        cr = rng.uniform(1.05, min(1.45, hh - 0.30))
        angle_deg = rng.choice([0.0, 90.0]) if hh < 2.2 else 0.0
        ang = math.radians(angle_deg)
        outer_center = _rounded_rect_loop(hw, hh, cr)
        outer_wall = _rotate_translate(_offset_closed_polyline(outer_center, +half_lane), ang)
        mid_wall = _rotate_translate(_offset_closed_polyline(outer_center, -half_lane), ang)
        inner_wall = _rotate_translate(
            _offset_closed_polyline(outer_center, -(half_lane + LANE_WIDTH_M)), ang
        )
        builder.add_polyline(outer_wall)
        # Dashed divider between the two concentric lanes so both lanes are drivable.
        builder.add_polyline(mid_wall, dashed=True, dash_len=0.11, gap_len=0.08)
        builder.add_polyline(inner_wall)

        # Place two crosswalks on the outer lane's opposite straights.
        cw_x = rng.uniform(-0.6, 0.6)
        p1 = _rotate_translate([(cw_x, -hh)], ang)[0]
        p2 = _rotate_translate([(-cw_x, +hh)], ang)[0]
        expected_crosswalks.append(builder.add_crosswalk(p1, ang))
        expected_crosswalks.append(builder.add_crosswalk(p2, ang + math.pi))

    else:  # chicane_loop
        # Asymmetric rounded loop with a gentle top chicane & wide straights.
        hw = rng.uniform(2.40, 2.75)
        hh = rng.uniform(2.05, 2.45)
        cr = rng.uniform(0.90, 1.10)
        dip = rng.uniform(0.28, 0.45) * rng.choice([-1.0, 1.0])
        pts: list[tuple[float, float]] = []
        pts.extend(_sample_arc(hw - cr, -hh + cr, cr, -90, 0))
        pts.extend(_sample_arc(hw - cr, hh - cr, cr, 0, 90)[1:])
        # Gentle sinusoidal chicane along the top straight from +(hw-cr) to -(hw-cr).
        x_span = hw - cr
        for k in range(1, 28):
            t = k / 28.0
            x = x_span * (1.0 - 2.0 * t)
            y = hh - dip * (math.sin(math.pi * t) ** 2)
            pts.append((x, y))
        pts.extend(_sample_arc(-hw + cr, hh - cr, cr, 90, 180)[1:])
        pts.extend(_sample_arc(-hw + cr, -hh + cr, cr, 180, 270)[1:])
        pts.append(pts[0])

        outer = _offset_closed_polyline(pts, +half_lane)
        inner = _offset_closed_polyline(pts, -half_lane)
        builder.add_polyline(outer)
        builder.add_polyline(inner)

        cw_x = rng.uniform(-0.8, 0.8)
        expected_crosswalks.append(builder.add_crosswalk((cw_x, -hh), 0.0))
        # Optional second crosswalk on the right vertical straight.
        cw_y = rng.uniform(-0.4, 0.4)
        expected_crosswalks.append(builder.add_crosswalk((hw, cw_y), math.pi / 2.0))

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(builder.text(), encoding="utf-8")
    return {
        "seed": int(seed),
        "topology": chosen,
        "obj_path": str(output_path),
        "expected_crosswalks": expected_crosswalks,
    }


if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--topology", choices=["dual_loop_cross", "stadium_dual_lane", "chicane_loop"])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    info = generate_random_track_obj(args.output, seed=args.seed, topology=args.topology)
    print(json.dumps(info, indent=2))
