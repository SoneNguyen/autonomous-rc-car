#!/usr/bin/env python3
"""Scan a track .obj map, auto-detect crosswalks & waypoints, generate a final
destination automatically, and plan an Ackermann-drivable path.

Works generically on both the teacher's BFMC track (`simulation/worlds/bfmc_track.obj`)
and any procedurally generated random track `.obj` mesh.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import random
from typing import Any

import cv2
import numpy as np


@dataclass
class CrosswalkZone:
    center_x: float
    center_y: float
    angle_rad: float  # stripe major axis (direction of road travel across stripes)
    stripe_count: int
    length_m: float
    width_m: float
    corners_world: list[tuple[float, float]]

    def to_dict(self) -> dict[str, Any]:
        return {
            "center_x": round(self.center_x, 4),
            "center_y": round(self.center_y, 4),
            "angle_rad": round(self.angle_rad, 4),
            "stripe_count": int(self.stripe_count),
            "length_m": round(self.length_m, 4),
            "width_m": round(self.width_m, 4),
            "corners_world": [[round(x, 4), round(y, 4)] for x, y in self.corners_world],
        }


@dataclass
class ChainPort:
    chain: int
    side: str  # "start" or "end"
    pos: np.ndarray
    direction: np.ndarray  # outward unit tangent


@dataclass
class ConnectorEdge:
    port_a: ChainPort
    port_b: ChainPort
    curve: np.ndarray  # world points from port_a.pos -> port_b.pos
    length_m: float
    min_clearance_m: float
    min_radius_m: float


@dataclass
class ScannedMap:
    obj_path: Path
    resolution_m: float
    xmin: float
    ymax: float
    width_px: int
    height_px: int
    paint_mask: np.ndarray
    crosswalk_mask: np.ndarray
    dashes_mask: np.ndarray
    dist_all_m: np.ndarray
    crosswalks: list[CrosswalkZone]
    chains: list[np.ndarray]  # list of (N, 2) world polylines
    chain_closed: list[bool]
    connectors: list[ConnectorEdge]
    main_chains: list[int]

    def to_px(self, x: float, y: float) -> tuple[int, int]:
        return (
            int(round((x - self.xmin) / self.resolution_m)),
            int(round((self.ymax - y) / self.resolution_m)),
        )

    def to_world(self, u: float, v: float) -> tuple[float, float]:
        return (
            self.xmin + u * self.resolution_m,
            self.ymax - v * self.resolution_m,
        )

    def clearance_at(self, x: float, y: float) -> float:
        u, v = self.to_px(x, y)
        if 0 <= u < self.width_px and 0 <= v < self.height_px:
            return float(self.dist_all_m[v, u])
        return 0.0


@dataclass
class PlannedRoute:
    start_pose: tuple[float, float, float]  # (x, y, yaw) world
    goal_pose: tuple[float, float, float]  # (x, y, yaw) world (auto-generated final destination)
    waypoints_world: list[tuple[float, float, float]]  # [(x, y, yaw), ...]
    route_length_m: float
    crosswalks_on_route: list[dict[str, Any]]
    chain_sequence: list[tuple[int, int]]  # [(chain_id, +1/-1), ...]
    min_turn_radius_m: float
    seed: int
    random_start: bool
    metadata: dict[str, Any] = field(default_factory=dict)

    def vehicle_relative_waypoints(self) -> list[tuple[float, float, float]]:
        ox, oy, oyaw = self.start_pose
        c, s = math.cos(oyaw), math.sin(oyaw)
        rel: list[tuple[float, float, float]] = []
        for x, y, yaw in self.waypoints_world:
            dx, dy = x - ox, y - oy
            rx = c * dx + s * dy
            ry = -s * dx + c * dy
            ryaw = math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw))
            rel.append((rx, ry, ryaw))
        # Unwrap yaw smoothly so interpolation never jumps across +/-pi.
        if not rel:
            return rel
        unwrapped = [rel[0]]
        for rx, ry, ryaw in rel[1:]:
            prev_yaw = unwrapped[-1][2]
            delta = math.atan2(math.sin(ryaw - prev_yaw), math.cos(ryaw - prev_yaw))
            unwrapped.append((rx, ry, prev_yaw + delta))
        return unwrapped


def _parse_obj(obj_path: Path) -> tuple[np.ndarray, list[list[int]]]:
    verts: list[tuple[float, float]] = []
    faces: list[list[int]] = []
    for raw in obj_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if line.startswith("v "):
            parts = line.split()
            verts.append((float(parts[1]), float(parts[2])))
        elif line.startswith("f "):
            idx = [int(tok.split("/")[0]) - 1 for tok in line.split()[1:]]
            if len(idx) >= 3:
                faces.append(idx)
    if not verts or not faces:
        raise ValueError(f"Track OBJ has no geometry: {obj_path}")
    return np.asarray(verts, dtype=np.float64), faces


def _thin_zhang_suen(binary: np.ndarray) -> np.ndarray:
    img = (binary > 0).astype(np.uint8)
    prev = np.zeros_like(img)
    while True:
        for step in (0, 1):
            p2 = np.roll(img, 1, axis=0)
            p3 = np.roll(np.roll(img, 1, axis=0), -1, axis=1)
            p4 = np.roll(img, -1, axis=1)
            p5 = np.roll(np.roll(img, -1, axis=0), -1, axis=1)
            p6 = np.roll(img, -1, axis=0)
            p7 = np.roll(np.roll(img, -1, axis=0), 1, axis=1)
            p8 = np.roll(img, 1, axis=1)
            p9 = np.roll(np.roll(img, 1, axis=0), 1, axis=1)
            neighbors = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            transitions = (
                ((p2 == 0) & (p3 == 1)).astype(np.uint8)
                + ((p3 == 0) & (p4 == 1)).astype(np.uint8)
                + ((p4 == 0) & (p5 == 1)).astype(np.uint8)
                + ((p5 == 0) & (p6 == 1)).astype(np.uint8)
                + ((p6 == 0) & (p7 == 1)).astype(np.uint8)
                + ((p7 == 0) & (p8 == 1)).astype(np.uint8)
                + ((p8 == 0) & (p9 == 1)).astype(np.uint8)
                + ((p9 == 0) & (p2 == 1)).astype(np.uint8)
            )
            if step == 0:
                m1, m2 = p2 * p4 * p6, p4 * p6 * p8
            else:
                m1, m2 = p2 * p4 * p8, p2 * p6 * p8
            rm = (img == 1) & (neighbors >= 2) & (neighbors <= 6) & (transitions == 1) & (m1 == 0) & (m2 == 0)
            img[rm] = 0
        if np.array_equal(img, prev):
            break
        prev = img.copy()
    return img


def _resample_polyline(pts: np.ndarray, step_m: float, *, closed: bool = False, smooth_iters: int = 4) -> np.ndarray:
    if len(pts) < 2:
        return pts.copy()
    arr = np.asarray(pts, dtype=np.float64)
    if closed and np.linalg.norm(arr[0] - arr[-1]) > 1e-6:
        arr = np.vstack([arr, arr[0]])
    diffs = np.diff(arr, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    arc = np.r_[0.0, np.cumsum(seg_lens)]
    total = float(arc[-1])
    if total < 1e-4:
        return arr
    n_pts = max(2, int(round(total / step_m)) + 1)
    s = np.linspace(0.0, total, n_pts)
    res = np.column_stack([np.interp(s, arc, arr[:, 0]), np.interp(s, arc, arr[:, 1])])
    for _ in range(smooth_iters):
        if closed and len(res) > 4:
            core = res[:-1]
            core = 0.25 * np.roll(core, 1, axis=0) + 0.50 * core + 0.25 * np.roll(core, -1, axis=0)
            res = np.vstack([core, core[0]])
        elif len(res) > 2:
            res[1:-1] = 0.25 * res[:-2] + 0.50 * res[1:-1] + 0.25 * res[2:]
    return res


def _polyline_length(pts: np.ndarray) -> float:
    if len(pts) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))


def _max_curvature(pts: np.ndarray) -> float:
    if len(pts) < 3:
        return 0.0
    d1 = np.diff(pts, axis=0)
    ds = np.linalg.norm(d1, axis=1)
    valid = ds > 1e-6
    if np.count_nonzero(valid) < 2:
        return 0.0
    tang = d1[valid] / ds[valid, None]
    ds_v = ds[valid]
    dots = np.clip(np.sum(tang[:-1] * tang[1:], axis=1), -1.0, 1.0)
    dth = np.arccos(dots)
    kappa = dth / np.maximum(0.5 * (ds_v[:-1] + ds_v[1:]), 1e-6)
    return float(np.max(kappa)) if len(kappa) else 0.0


def _detect_crosswalks_and_dashes(
    paint: np.ndarray,
    res: float,
    to_world_fn,
) -> tuple[list[CrosswalkZone], np.ndarray, np.ndarray, list[tuple[float, float]]]:
    num, labels, stats, _ = cv2.connectedComponentsWithStats(paint, 8)
    bars: list[dict[str, Any]] = []
    dash_centers: list[tuple[float, float]] = []
    crosswalk_mask = np.zeros_like(paint)
    dashes_mask = np.zeros_like(paint)

    for i in range(1, num):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < 4:
            continue
        ys, xs = np.where(labels == i)
        pts = np.column_stack([xs, ys]).astype(np.float32)
        rect = cv2.minAreaRect(pts)
        (cx, cy), (rw, rh), angle = rect
        major = max(rw, rh) * res
        minor = min(rw, rh) * res
        angle_rad = (math.radians(angle + 90.0) if rw < rh else math.radians(angle)) % math.pi
        fill = area / max(1.0, rw * rh)
        if (
            0.18 <= major <= 0.80
            and 0.012 <= minor <= 0.09
            and (major / max(minor, 1e-6)) >= 3.0
            and fill >= 0.55
        ):
            bars.append({
                "id": i,
                "cx": float(cx),
                "cy": float(cy),
                "major": float(major),
                "minor": float(minor),
                "angle": float(angle_rad),
                "rect": rect,
            })
        elif major < 0.22:
            dashes_mask[labels == i] = 255
            dash_centers.append((float(cx), float(cy)))

    used: set[int] = set()
    crosswalks: list[CrosswalkZone] = []
    for idx, bar in enumerate(bars):
        if idx in used:
            continue
        cluster = [idx]
        used.add(idx)
        changed = True
        while changed:
            changed = False
            for j, other in enumerate(bars):
                if j in used:
                    continue
                for k in cluster:
                    bk = bars[k]
                    da = abs(other["angle"] - bk["angle"])
                    da = min(da, math.pi - da)
                    if da > math.radians(15.0):
                        continue
                    if min(other["major"], bk["major"]) / max(other["major"], bk["major"]) < 0.65:
                        continue
                    dx = (other["cx"] - bk["cx"]) * res
                    dy = (other["cy"] - bk["cy"]) * res
                    ux, uy = math.cos(bk["angle"]), math.sin(bk["angle"])
                    along = abs(dx * ux + dy * uy)
                    perp = abs(-dx * uy + dy * ux)
                    if along < 0.16 and 0.035 <= perp <= 0.16:
                        cluster.append(j)
                        used.add(j)
                        changed = True
                        break
        if len(cluster) >= 3:
            all_pts = []
            for k in cluster:
                crosswalk_mask[labels == bars[k]["id"]] = 255
                all_pts.extend(cv2.boxPoints(bars[k]["rect"]))
            hull_rect = cv2.minAreaRect(np.asarray(all_pts, dtype=np.float32))
            box_px = cv2.boxPoints(hull_rect)
            corners_world = [to_world_fn(float(u), float(v)) for u, v in box_px]
            # Average circular orientation in [0, pi)
            sin2 = sum(math.sin(2.0 * bars[k]["angle"]) for k in cluster)
            cos2 = sum(math.cos(2.0 * bars[k]["angle"]) for k in cluster)
            img_angle = (0.5 * math.atan2(sin2, cos2)) % math.pi
            # Image Y is inverted relative to world Y -> negate angle for world frame.
            world_angle = (-img_angle) % math.pi
            cx_m, cy_m = to_world_fn(
                float(np.mean([bars[k]["cx"] for k in cluster])),
                float(np.mean([bars[k]["cy"] for k in cluster])),
            )
            length_m = float(np.mean([bars[k]["major"] for k in cluster]))
            # Measure span perpendicular to stripe major axis.
            ux, uy = math.cos(img_angle), math.sin(img_angle)
            vx, vy = -uy, ux
            proj_v = [(p[0] - hull_rect[0][0]) * vx + (p[1] - hull_rect[0][1]) * vy for p in box_px]
            width_m = float(max(proj_v) - min(proj_v)) * res
            crosswalks.append(CrosswalkZone(
                center_x=cx_m,
                center_y=cy_m,
                angle_rad=world_angle,
                stripe_count=len(cluster),
                length_m=length_m,
                width_m=width_m,
                corners_world=corners_world,
            ))

    return crosswalks, crosswalk_mask, dashes_mask, dash_centers


def _extract_chains_from_skeleton(skel: np.ndarray, to_world_fn) -> tuple[list[np.ndarray], list[bool]]:
    n_sk, sk_lbl, _, _ = cv2.connectedComponentsWithStats(skel, 8)
    chains: list[np.ndarray] = []
    closed_flags: list[bool] = []

    for comp_id in range(1, n_sk):
        ys, xs = np.where(sk_lbl == comp_id)
        pts_set = set(zip(xs.tolist(), ys.tolist()))
        if len(pts_set) < 25:
            continue
        adj: dict[tuple[int, int], list[tuple[int, int]]] = {
            p: [
                (p[0] + dx, p[1] + dy)
                for dx in (-1, 0, 1)
                for dy in (-1, 0, 1)
                if (dx or dy) and (p[0] + dx, p[1] + dy) in pts_set
            ]
            for p in pts_set
        }
        # Prune short spurs (< 25 px).
        for _ in range(30):
            endpoints = [p for p, nbs in adj.items() if len(nbs) == 1]
            removed = False
            for ep in endpoints:
                if ep not in adj:
                    continue
                ch = [ep]
                cur = ep
                prev = None
                while len(adj.get(cur, [])) <= 2 and len(ch) < 25:
                    nbs = [n for n in adj[cur] if n != prev]
                    if not nbs:
                        break
                    nxt = nbs[0]
                    if len(adj[nxt]) >= 3:
                        for node in ch:
                            for nb in list(adj[node]):
                                if nb in adj and node in adj[nb]:
                                    adj[nb].remove(node)
                            del adj[node]
                        removed = True
                        break
                    prev, cur = cur, nxt
                    ch.append(cur)
            if not removed:
                break
        # Break 3-cycle diagonal shortcuts at pixel corners so smooth curves keep degree 2.
        for p in list(adj.keys()):
            if len(adj[p]) < 3:
                continue
            for nb in list(adj[p]):
                if abs(nb[0] - p[0]) == 1 and abs(nb[1] - p[1]) == 1:
                    o1, o2 = (nb[0], p[1]), (p[0], nb[1])
                    if (o1 in adj) ^ (o2 in adj):
                        if nb in adj[p]:
                            adj[p].remove(nb)
                        if p in adj[nb]:
                            adj[nb].remove(p)

        special = {p for p, nbs in adj.items() if len(nbs) != 2}
        visited: set[tuple[tuple[int, int], tuple[int, int]]] = set()

        for start_node in sorted(special):
            for nb in adj[start_node]:
                ek = tuple(sorted((start_node, nb)))
                if ek in visited:
                    continue
                ch = [start_node, nb]
                visited.add(ek)
                prev, cur = start_node, nb
                while cur not in special:
                    nxts = [n for n in adj[cur] if n != prev]
                    if not nxts:
                        break
                    nxt = nxts[0]
                    ek2 = tuple(sorted((cur, nxt)))
                    if ek2 in visited:
                        break
                    visited.add(ek2)
                    ch.append(nxt)
                    prev, cur = cur, nxt
                if len(ch) >= 20:
                    wpts = np.asarray([to_world_fn(u, v) for u, v in ch], dtype=np.float64)
                    is_closed = math.hypot(*(wpts[0] - wpts[-1])) < 0.12
                    chains.append(_resample_polyline(wpts, 0.10, closed=is_closed))
                    closed_flags.append(is_closed)

        # Pure closed loops with zero degree!=2 nodes.
        for p in sorted(adj.keys()):
            if p in special:
                continue
            for nb in adj[p]:
                ek = tuple(sorted((p, nb)))
                if ek in visited:
                    continue
                ch = [p, nb]
                visited.add(ek)
                prev, cur = p, nb
                while True:
                    nxts = [n for n in adj[cur] if n != prev]
                    if not nxts:
                        break
                    nxt = nxts[0]
                    ek2 = tuple(sorted((cur, nxt)))
                    if ek2 in visited:
                        break
                    visited.add(ek2)
                    ch.append(nxt)
                    prev, cur = cur, nxt
                if len(ch) >= 20:
                    wpts = np.asarray([to_world_fn(u, v) for u, v in ch], dtype=np.float64)
                    chains.append(_resample_polyline(wpts, 0.10, closed=True))
                    closed_flags.append(True)

    return chains, closed_flags


def scan_track_map(obj_path: Path | str, *, resolution_m: float = 0.01) -> ScannedMap:
    """Scan a track markings .obj mesh and auto-detect crosswalks, lanes, and road graph."""
    obj_path = Path(obj_path)
    verts, faces = _parse_obj(obj_path)
    res = float(resolution_m)
    pad = 0.50
    xmin = float(verts[:, 0].min()) - pad
    ymin = float(verts[:, 1].min()) - pad
    xmax = float(verts[:, 0].max()) + pad
    ymax = float(verts[:, 1].max()) + pad
    width_px = int(math.ceil((xmax - xmin) / res))
    height_px = int(math.ceil((ymax - ymin) / res))

    def to_px(x: float, y: float) -> tuple[int, int]:
        return int(round((x - xmin) / res)), int(round((ymax - y) / res))

    def to_world(u: float, v: float) -> tuple[float, float]:
        return xmin + u * res, ymax - v * res

    paint = np.zeros((height_px, width_px), dtype=np.uint8)
    for face in faces:
        poly = np.asarray([to_px(float(verts[i, 0]), float(verts[i, 1])) for i in face], dtype=np.int32)
        cv2.fillPoly(paint, [poly], 255)

    # 1. Detect crosswalks & dashes.
    crosswalks, crosswalk_mask, dashes_mask, dash_centers = _detect_crosswalks_and_dashes(
        paint, res, to_world
    )

    # 2. Build lane boundary mask (erase crosswalk stripes + adjacent stop bars so lanes stay connected).
    lane_walls = paint.copy()
    lane_walls[crosswalk_mask > 0] = 0
    for cw in crosswalks:
        box_px = np.asarray([to_px(x, y) for x, y in cw.corners_world], dtype=np.float64)
        cx, cy = float(box_px[:, 0].mean()), float(box_px[:, 1].mean())
        img_ang = (-cw.angle_rad) % math.pi
        ux, uy = math.cos(img_ang), math.sin(img_ang)
        vx, vy = -uy, ux
        proj_u = (box_px[:, 0] - cx) * ux + (box_px[:, 1] - cy) * uy
        proj_v = (box_px[:, 0] - cx) * vx + (box_px[:, 1] - cy) * vy
        u_half = float(np.max(np.abs(proj_u))) + 0.18 / res
        v_half = max(1.0, float(np.max(np.abs(proj_v))) - 0.015 / res)
        corners = np.asarray([
            [cx + su * u_half * ux + sv * v_half * vx, cy + su * u_half * uy + sv * v_half * vy]
            for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ], dtype=np.int32)
        cv2.fillPoly(lane_walls, [corners], 0)

    # Connect nearby dashes into continuous lane dividers (separates dual lanes & parking bays).
    dash_connected = lane_walls.copy()
    for i in range(len(dash_centers)):
        x1, y1 = dash_centers[i]
        for j in range(i + 1, len(dash_centers)):
            x2, y2 = dash_centers[j]
            if 0.04 < math.hypot(x2 - x1, y2 - y1) * res < 0.25:
                cv2.line(
                    dash_connected,
                    (int(round(x1)), int(round(y1))),
                    (int(round(x2)), int(round(y2))),
                    255,
                    2,
                )

    # 3. Extract drivable lane corridors via morphological opening by disk of radius R_lane_max.
    dist_all = cv2.distanceTransform(255 - dash_connected, cv2.DIST_L2, 5) * res
    r_lane_max = 0.29
    k_big = int(round(r_lane_max / res)) * 2 + 1
    large_open = cv2.dilate(
        (dist_all > r_lane_max).astype(np.uint8) * 255,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_big, k_big)),
    )
    lane_mask = ((dash_connected == 0) & (large_open == 0)).astype(np.uint8) * 255
    lane_dist = cv2.distanceTransform(lane_mask, cv2.DIST_L2, 5) * res
    lane_core = (lane_dist >= 0.08).astype(np.uint8) * 255
    lane_core = cv2.morphologyEx(lane_core, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    lane_core = cv2.morphologyEx(lane_core, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    lane_core[dash_connected > 0] = 0

    # Keep lane ribbons long enough to be real road lanes (drops parking pockets & small noise).
    n_cc, cc_lbl, cc_stats, _ = cv2.connectedComponentsWithStats(lane_core, 8)
    filtered_lanes = np.zeros_like(lane_core)
    for i in range(1, n_cc):
        area_m2 = cc_stats[i, cv2.CC_STAT_AREA] * res * res
        w_m = cc_stats[i, cv2.CC_STAT_WIDTH] * res
        h_m = cc_stats[i, cv2.CC_STAT_HEIGHT] * res
        if area_m2 >= 0.25 and max(w_m, h_m) >= 1.0:
            filtered_lanes[cc_lbl == i] = 255

    # 4. Skeletonize and extract clean lane chains.
    skel = _thin_zhang_suen(filtered_lanes)
    raw_chains, closed_flags = _extract_chains_from_skeleton(skel, to_world)

    # Trim flared tip points where the skeleton drifted close to a wall (< 0.15m).
    chains: list[np.ndarray] = []
    for wc, is_closed in zip(raw_chains, closed_flags):
        if is_closed:
            chains.append(wc)
            continue
        s_i, e_i = 0, len(wc) - 1
        while e_i - s_i > 6:
            u, v = to_px(float(wc[s_i, 0]), float(wc[s_i, 1]))
            if 0 <= u < width_px and 0 <= v < height_px and dist_all[v, u] < 0.15:
                s_i += 1
            else:
                break
        while e_i - s_i > 6:
            u, v = to_px(float(wc[e_i, 0]), float(wc[e_i, 1]))
            if 0 <= u < width_px and 0 <= v < height_px and dist_all[v, u] < 0.15:
                e_i -= 1
            else:
                break
        chains.append(wc[s_i : e_i + 1])

    # 5. Connect open chain endpoints across intersections using smooth Hermite curves.
    ports: list[ChainPort] = []
    for ci, (wc, is_closed) in enumerate(zip(chains, closed_flags)):
        if is_closed or len(wc) < 3:
            continue
        for side, idx, ref_idx in (
            ("start", 0, min(4, len(wc) - 1)),
            ("end", -1, max(-5, -len(wc))),
        ):
            p = wc[idx]
            t = p - wc[ref_idx]
            t = t / max(1e-9, float(np.linalg.norm(t)))
            ports.append(ChainPort(chain=ci, side=side, pos=p, direction=t))

    connectors: list[ConnectorEdge] = []
    for i in range(len(ports)):
        for j in range(i + 1, len(ports)):
            a, b = ports[i], ports[j]
            if a.chain == b.chain:
                continue
            p0, t0 = a.pos, a.direction
            p1, t1 = b.pos, -b.direction
            chord = float(np.linalg.norm(p1 - p0))
            if chord < 0.18 or chord > 3.1:
                continue
            u_ab = (p1 - p0) / chord
            if float(np.dot(t0, u_ab)) < 0.25 or float(np.dot(t1, u_ab)) < 0.25:
                continue

            best = None
            for tension in (0.65, 0.85, 0.50, 1.0):
                m0, m1 = t0 * (chord * tension), t1 * (chord * tension)
                n_samp = max(25, int(chord / 0.03))
                ts = np.linspace(0.0, 1.0, n_samp)
                h00 = 2 * ts**3 - 3 * ts**2 + 1
                h10 = ts**3 - 2 * ts**2 + ts
                h01 = -2 * ts**3 + 3 * ts**2
                h11 = ts**3 - ts**2
                curve = h00[:, None] * p0 + h10[:, None] * m0 + h01[:, None] * p1 + h11[:, None] * m1
                d1 = np.diff(curve, axis=0)
                ds = np.linalg.norm(d1, axis=1)
                arc_s = np.r_[0.0, np.cumsum(ds)]
                total_l = float(arc_s[-1])
                if total_l > chord * 1.45:
                    continue
                max_k = _max_curvature(curve)
                # Ensure Ackermann-drivable turning radius (>= 0.35m).
                if max_k > (1.0 / 0.35):
                    continue

                ok = True
                in_paint_run = 0.0
                crossings_start = 0
                crossings_end = 0
                prev_paint = False
                min_mid_clr = 999.0
                for k_idx, pt in enumerate(curve):
                    u, v = to_px(float(pt[0]), float(pt[1]))
                    if not (0 <= u < width_px and 0 <= v < height_px):
                        ok = False
                        break
                    s_here = float(arc_s[k_idx])
                    clr = float(dist_all[v, u])
                    is_paint = (dash_connected[v, u] > 0) or (clr < 0.03)
                    in_start = s_here <= 0.55
                    in_end = (total_l - s_here) <= 0.55
                    if not in_start and not in_end:
                        if clr < 0.13:
                            ok = False
                            break
                        min_mid_clr = min(min_mid_clr, clr)
                    else:
                        if is_paint:
                            if not prev_paint:
                                if in_start:
                                    crossings_start += 1
                                else:
                                    crossings_end += 1
                            in_paint_run += float(ds[k_idx - 1]) if k_idx > 0 else 0.03
                            if in_paint_run > 0.10:
                                ok = False
                                break
                        else:
                            in_paint_run = 0.0
                    prev_paint = is_paint

                if ok and crossings_start <= 1 and crossings_end <= 1:
                    score = max_k * 0.6 + (total_l / chord)
                    if best is None or score < best[0]:
                        best = (score, curve, total_l, min_mid_clr, 1.0 / max(max_k, 1e-4))
            if best is not None:
                _, curve, total_l, min_mid_clr, min_r = best
                connectors.append(ConnectorEdge(
                    port_a=a,
                    port_b=b,
                    curve=_resample_polyline(curve, 0.10, smooth_iters=1),
                    length_m=total_l,
                    min_clearance_m=min_mid_clr,
                    min_radius_m=min_r,
                ))

    # 6. Keep ONLY the largest connected component of road chains.
    if not chains:
        raise ValueError(f"No drivable road lanes detected in {obj_path}")
    parent = list(range(len(chains)))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for conn in connectors:
        ra, rb = find(conn.port_a.chain), find(conn.port_b.chain)
        if ra != rb:
            parent[ra] = rb

    comp_len: dict[int, float] = defaultdict(float)
    for ci, wc in enumerate(chains):
        comp_len[find(ci)] += _polyline_length(wc)
    main_root = max(comp_len, key=comp_len.get)
    main_chains = sorted(ci for ci in range(len(chains)) if find(ci) == main_root)
    main_set = set(main_chains)
    main_connectors = [
        c for c in connectors if c.port_a.chain in main_set and c.port_b.chain in main_set
    ]

    return ScannedMap(
        obj_path=obj_path,
        resolution_m=res,
        xmin=xmin,
        ymax=ymax,
        width_px=width_px,
        height_px=height_px,
        paint_mask=paint,
        crosswalk_mask=crosswalk_mask,
        dashes_mask=dashes_mask,
        dist_all_m=dist_all,
        crosswalks=crosswalks,
        chains=chains,
        chain_closed=closed_flags,
        connectors=main_connectors,
        main_chains=main_chains,
    )


def _points_with_headings(xy: np.ndarray) -> list[tuple[float, float, float]]:
    if len(xy) < 2:
        return [(float(xy[0, 0]), float(xy[0, 1]), 0.0)]
    yaws = []
    for i in range(len(xy)):
        if i == 0:
            dx, dy = xy[1, 0] - xy[0, 0], xy[1, 1] - xy[0, 1]
        elif i == len(xy) - 1:
            dx, dy = xy[-1, 0] - xy[-2, 0], xy[-1, 1] - xy[-2, 1]
        else:
            dx, dy = xy[i + 1, 0] - xy[i - 1, 0], xy[i + 1, 1] - xy[i - 1, 1]
        yaws.append(math.atan2(float(dy), float(dx)))
    return [(float(xy[i, 0]), float(xy[i, 1]), yaws[i]) for i in range(len(xy))]


def _crosswalks_along_polyline(
    scanned: ScannedMap,
    xy: np.ndarray,
) -> list[dict[str, Any]]:
    if not scanned.crosswalks or len(xy) < 2:
        return []
    segs = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(segs)]
    hits: list[dict[str, Any]] = []
    for idx, cw in enumerate(scanned.crosswalks):
        dists = np.linalg.norm(xy - np.array([cw.center_x, cw.center_y]), axis=1)
        min_i = int(np.argmin(dists))
        if float(dists[min_i]) <= 0.28:
            hits.append({
                "crosswalk_index": idx,
                "progress_m": round(float(arc[min_i]), 3),
                **cw.to_dict(),
            })
    hits.sort(key=lambda item: item["progress_m"])
    return hits


def _distance_to_nearest_crosswalk(scanned: ScannedMap, x: float, y: float) -> float:
    if not scanned.crosswalks:
        return float("inf")
    return min(math.hypot(x - cw.center_x, y - cw.center_y) for cw in scanned.crosswalks)


def _directed_chain_points(scanned: ScannedMap, chain_id: int, direction: int) -> np.ndarray:
    pts = scanned.chains[chain_id]
    return pts if direction > 0 else pts[::-1].copy()


def _snap_pose_to_map(
    scanned: ScannedMap,
    pose: tuple[float, float, float],
) -> tuple[int, int, int]:
    """Return (chain_id, direction +1/-1, point_index_in_directed_chain)."""
    px, py, pyaw = pose
    tx, ty = math.cos(pyaw), math.sin(pyaw)
    best = (float("inf"), scanned.main_chains[0], 1, 0)
    for ci in scanned.main_chains:
        for direction in (1, -1):
            pts = _directed_chain_points(scanned, ci, direction)
            for idx in range(len(pts) - 1):
                d = math.hypot(float(pts[idx, 0]) - px, float(pts[idx, 1]) - py)
                seg = pts[idx + 1] - pts[idx]
                sn = float(np.linalg.norm(seg))
                if sn < 1e-6:
                    continue
                align = float(seg[0] * tx + seg[1] * ty) / sn
                # Strongly prefer matching heading direction.
                cost = d + 0.55 * (1.0 - align)
                if cost < best[0]:
                    best = (cost, ci, direction, idx)
    return best[1], best[2], best[3]


def _build_port_adjacency(scanned: ScannedMap) -> dict[tuple[int, str], list[tuple[int, int, np.ndarray]]]:
    """Map exiting (chain_id, exit_side) -> list of (next_chain_id, next_dir, connector_pts)."""
    adj: dict[tuple[int, str], list[tuple[int, int, np.ndarray]]] = defaultdict(list)
    for conn in scanned.connectors:
        # Exiting port_a enters port_b: if port_b is "start", we traverse chain_b forward (+1); if "end", backward (-1).
        dir_b = 1 if conn.port_b.side == "start" else -1
        adj[(conn.port_a.chain, conn.port_a.side)].append((conn.port_b.chain, dir_b, conn.curve))
        dir_a = 1 if conn.port_a.side == "start" else -1
        adj[(conn.port_b.chain, conn.port_b.side)].append((conn.port_a.chain, dir_a, conn.curve[::-1].copy()))
    return adj


def _assemble_route_xy(
    scanned: ScannedMap,
    start_state: tuple[int, int, int],
    hops: list[tuple[int, int, np.ndarray]],
    goal_idx_on_last: int,
) -> np.ndarray:
    ci0, dir0, idx0 = start_state
    pts0 = _directed_chain_points(scanned, ci0, dir0)
    if not hops:
        piece = pts0[idx0 : goal_idx_on_last + 1]
        return _resample_polyline(piece, 0.18, smooth_iters=3)
    chunks = [pts0[idx0:]]
    for h_i, (nxt_c, nxt_d, conn_curve) in enumerate(hops):
        # Skip duplicate boundary points at junctions.
        if len(conn_curve) > 2:
            chunks.append(conn_curve[1:-1])
        nxt_pts = _directed_chain_points(scanned, nxt_c, nxt_d)
        if h_i == len(hops) - 1:
            chunks.append(nxt_pts[: goal_idx_on_last + 1])
        else:
            chunks.append(nxt_pts)
    merged = np.vstack(chunks)
    return _resample_polyline(merged, 0.18, smooth_iters=3)


def _generate_candidate_routes_from_start(
    scanned: ScannedMap,
    start_state: tuple[int, int, int],
    *,
    min_length_m: float = 6.0,
    max_length_m: float = 22.0,
) -> list[dict[str, Any]]:
    ci0, dir0, idx0 = start_state
    candidates: list[dict[str, Any]] = []

    # Special case: closed loop chain (e.g., oval or stadium random track).
    if scanned.chain_closed[ci0]:
        pts = _directed_chain_points(scanned, ci0, dir0)
        # Re-index so start is index 0 without duplicate final point.
        ring = pts[:-1]
        rolled = np.vstack([ring[idx0:], ring[:idx0]])
        total_len = _polyline_length(rolled)
        if total_len >= min_length_m:
            for frac in (0.60, 0.72, 0.82, 0.88):
                g_idx = max(5, min(len(rolled) - 3, int(round(len(rolled) * frac))))
                goal_pt = rolled[g_idx]
                if _distance_to_nearest_crosswalk(scanned, float(goal_pt[0]), float(goal_pt[1])) < 0.55:
                    continue
                xy = _resample_polyline(rolled[: g_idx + 1], 0.18, smooth_iters=3)
                length = _polyline_length(xy)
                if min_length_m <= length <= max_length_m:
                    cws = _crosswalks_along_polyline(scanned, xy)
                    max_k = _max_curvature(xy)
                    candidates.append({
                        "xy": xy,
                        "length_m": length,
                        "crosswalks": cws,
                        "chains": [(ci0, dir0)],
                        "min_radius_m": 1.0 / max(max_k, 1e-4),
                    })
        return candidates

    adj = _build_port_adjacency(scanned)

    # DFS over simple directed chain sequences (up to 4 hops).
    def dfs(
        cur_c: int,
        cur_d: int,
        visited_directed: set[tuple[int, int]],
        hops: list[tuple[int, int, np.ndarray]],
        len_so_far: float,
    ) -> None:
        cur_pts = _directed_chain_points(scanned, cur_c, cur_d)
        start_idx = idx0 if not hops else 0
        # Evaluate candidate final destinations along this chain.
        seg_dists = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(cur_pts[start_idx:], axis=0), axis=1))]
        for local_i in range(4, len(seg_dists), 5):
            g_idx = start_idx + local_i
            total_est = len_so_far + float(seg_dists[local_i])
            if total_est < min_length_m or total_est > max_length_m:
                continue
            gx, gy = float(cur_pts[g_idx, 0]), float(cur_pts[g_idx, 1])
            if _distance_to_nearest_crosswalk(scanned, gx, gy) < 0.55:
                continue
            if scanned.clearance_at(gx, gy) < 0.13:
                continue
            xy = _assemble_route_xy(scanned, start_state, hops, g_idx)
            length = _polyline_length(xy)
            if not (min_length_m <= length <= max_length_m):
                continue
            max_k = _max_curvature(xy)
            if max_k > (1.0 / 0.30):
                continue
            cws = _crosswalks_along_polyline(scanned, xy)
            candidates.append({
                "xy": xy,
                "length_m": length,
                "crosswalks": cws,
                "chains": [(ci0, dir0)] + [(c, d) for c, d, _ in hops],
                "min_radius_m": 1.0 / max(max_k, 1e-4),
            })

        # Also consider the very end of the chain (if near finish bay).
        last_i = len(cur_pts) - 1
        if last_i > start_idx + 4:
            total_end = len_so_far + float(seg_dists[-1])
            gx, gy = float(cur_pts[last_i, 0]), float(cur_pts[last_i, 1])
            if (
                min_length_m <= total_end <= max_length_m
                and _distance_to_nearest_crosswalk(scanned, gx, gy) >= 0.55
            ):
                xy = _assemble_route_xy(scanned, start_state, hops, last_i)
                length = _polyline_length(xy)
                max_k = _max_curvature(xy)
                if min_length_m <= length <= max_length_m and max_k <= (1.0 / 0.30):
                    cws = _crosswalks_along_polyline(scanned, xy)
                    candidates.append({
                        "xy": xy,
                        "length_m": length,
                        "crosswalks": cws,
                        "chains": [(ci0, dir0)] + [(c, d) for c, d, _ in hops],
                        "min_radius_m": 1.0 / max(max_k, 1e-4),
                    })

        if len(hops) >= 3 or len_so_far + float(seg_dists[-1]) > max_length_m:
            return
        exit_side = "end" if cur_d > 0 else "start"
        for nxt_c, nxt_d, conn_curve in adj.get((cur_c, exit_side), []):
            # Never revisit the exact same chain in either direction (prevents backtracking overlaps).
            if any(c == nxt_c for c, _ in visited_directed):
                continue
            conn_len = _polyline_length(conn_curve)
            nxt_len = len_so_far + float(seg_dists[-1]) + conn_len
            if nxt_len > max_length_m:
                continue
            dfs(
                nxt_c,
                nxt_d,
                visited_directed | {(nxt_c, nxt_d)},
                hops + [(nxt_c, nxt_d, conn_curve)],
                nxt_len,
            )

    dfs(ci0, dir0, {(ci0, dir0)}, [], 0.0)
    return candidates


def _score_candidate(cand: dict[str, Any], *, target_length_m: float = 15.0) -> float:
    has_cw = 1.0 if cand["crosswalks"] else 0.0
    # Prefer crosswalks that are at least 1.5m into the route so the camera sees approach cleanly.
    good_cw = 1.0 if any(cw["progress_m"] >= 1.5 for cw in cand["crosswalks"]) else 0.0
    len_score = 1.0 - min(1.0, abs(cand["length_m"] - target_length_m) / target_length_m)
    radius_bonus = min(1.0, cand["min_radius_m"] / 0.65)
    # Prefer paths that don't self-approach too closely.
    xy = cand["xy"]
    sep_penalty = 0.0
    if len(xy) > 20:
        dmat = np.linalg.norm(xy[:, None, :] - xy[None, :, :], axis=2)
        idx = np.arange(len(xy))
        far_mask = np.abs(idx[:, None] - idx[None, :]) > 15
        min_nonlocal = float(np.min(dmat[far_mask])) if np.any(far_mask) else 1.0
        if min_nonlocal < 0.30:
            sep_penalty = 2.0
    return 4.0 * good_cw + 2.0 * has_cw + 2.0 * len_score + 0.8 * radius_bonus - sep_penalty


def plan_route(
    scanned: ScannedMap,
    *,
    seed: int = 87002,
    random_start: bool = False,
    start_pose_world: tuple[float, float, float] | None = None,
    min_length_m: float = 6.5,
    max_length_m: float = 21.0,
) -> PlannedRoute:
    """Auto-plan a smooth drivable path and auto-generate a final destination."""
    rng = random.Random(int(seed))

    if not random_start and start_pose_world is not None:
        start_state = _snap_pose_to_map(scanned, start_pose_world)
        candidates = _generate_candidate_routes_from_start(
            scanned, start_state, min_length_m=min_length_m, max_length_m=max_length_m
        )
        if not candidates:
            # Relax minimum length if the snapped start is near a dead end.
            candidates = _generate_candidate_routes_from_start(
                scanned, start_state, min_length_m=2.5, max_length_m=max_length_m
            )
        if not candidates:
            raise ValueError(f"No drivable path found from start pose {start_pose_world}")
        candidates.sort(key=lambda c: _score_candidate(c), reverse=True)
        # Deterministically pick among the top candidates using seed so the final
        # destination is genuinely auto-generated (and reproducible per seed).
        top_k = candidates[: min(5, len(candidates))]
        chosen = top_k[0] if seed == 87002 else rng.choice(top_k)
    else:
        # Random start point across the scanned road network!
        start_pool: list[tuple[int, int, int]] = []
        for ci in scanned.main_chains:
            for direction in (1, -1):
                pts = _directed_chain_points(scanned, ci, direction)
                margin = 3 if not scanned.chain_closed[ci] else 0
                for idx in range(margin, max(margin + 1, len(pts) - margin - 2), 4):
                    x, y = float(pts[idx, 0]), float(pts[idx, 1])
                    if scanned.clearance_at(x, y) < 0.14:
                        continue
                    if _distance_to_nearest_crosswalk(scanned, x, y) < 0.70:
                        continue
                    start_pool.append((ci, direction, idx))
        if not start_pool:
            raise ValueError("No valid random start positions found on scanned map")
        rng.shuffle(start_pool)

        chosen = None
        fallback_choice = None
        for candidate_start in start_pool[:30]:
            cands = _generate_candidate_routes_from_start(
                scanned, candidate_start, min_length_m=min_length_m, max_length_m=max_length_m
            )
            if not cands:
                continue
            cands.sort(key=lambda c: _score_candidate(c), reverse=True)
            best_here = cands[0]
            if fallback_choice is None or _score_candidate(best_here) > _score_candidate(fallback_choice):
                fallback_choice = best_here
            # Prefer a random start from which a crosswalk-traversing route exists (when map has crosswalks).
            if not scanned.crosswalks or any(cw["progress_m"] >= 1.5 for cw in best_here["crosswalks"]):
                top_k = [c for c in cands[:6] if not scanned.crosswalks or any(cw["progress_m"] >= 1.5 for cw in c["crosswalks"])]
                chosen = rng.choice(top_k or cands[:3])
                break
        if chosen is None:
            chosen = fallback_choice
        if chosen is None:
            raise ValueError("Could not auto-plan any valid route from random start points")

    xy = chosen["xy"]
    waypoints_world = _points_with_headings(xy)
    route_length = _polyline_length(xy)
    return PlannedRoute(
        start_pose=waypoints_world[0],
        goal_pose=waypoints_world[-1],
        waypoints_world=waypoints_world,
        route_length_m=route_length,
        crosswalks_on_route=chosen["crosswalks"],
        chain_sequence=chosen["chains"],
        min_turn_radius_m=float(chosen["min_radius_m"]),
        seed=int(seed),
        random_start=bool(random_start),
        metadata={
            "obj_path": str(scanned.obj_path),
            "detected_crosswalks": [cw.to_dict() for cw in scanned.crosswalks],
            "main_chain_count": len(scanned.main_chains),
            "connector_count": len(scanned.connectors),
            "waypoint_count": len(waypoints_world),
        },
    )


def build_planned_scenario(
    base_scenario: dict[str, Any],
    plan: PlannedRoute,
    *,
    map_mode: str = "teacher",
) -> dict[str, Any]:
    """Create a schema-valid scenario dict populated with auto-planned start, goal & waypoints."""
    origin_meta = {
        "unit": "m",
        "provenance": f"Auto-planned from scanned {map_mode} track map (seed={plan.seed})",
        "status": "derived",
    }
    heading_meta = {
        "unit": "rad",
        "provenance": f"Auto-planned tangent heading (seed={plan.seed})",
        "status": "derived",
    }

    def m_dist(val: float) -> dict[str, Any]:
        return {"value": round(float(val), 6), **origin_meta}

    def m_ang(val: float) -> dict[str, Any]:
        return {"value": round(float(val), 6), **heading_meta}

    rel_wpts = plan.vehicle_relative_waypoints()
    # Compute exact chord length from the rounded relative waypoints so
    # test/schema invariants hold to 1e-6.
    rounded_rel = [(round(x, 6), round(y, 6), round(yaw, 6)) for x, y, yaw in rel_wpts]
    exact_len = sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip(rounded_rel, rounded_rel[1:])
    )
    entry_speed = float(base_scenario["entry_speed_mps"]["value"])
    speed_meas = {
        "value": entry_speed,
        "unit": "m/s",
        "provenance": base_scenario["entry_speed_mps"].get("provenance", "RC entry speed"),
        "status": base_scenario["entry_speed_mps"].get("status", "derived"),
    }
    timeout_s = max(120, int(math.ceil(exact_len / max(0.12, entry_speed * 0.55) + 45)))

    return {
        "schema_version": "1.0",
        "scenario_id": base_scenario["scenario_id"],
        "seed": max(1, int(plan.seed)),
        "run_purpose": base_scenario["run_purpose"],
        "world_path": base_scenario["world_path"],
        "lighting_profile": base_scenario["lighting_profile"],
        "vehicle_preset": base_scenario["vehicle_preset"],
        "entry_speed_mps": speed_meas,
        "start_pose": {
            "x": m_dist(plan.start_pose[0]),
            "y": m_dist(plan.start_pose[1]),
            "yaw": m_ang(plan.start_pose[2]),
        },
        "route": {
            "frame": "vehicle_relative",
            "waypoints": [
                {"x": m_dist(rx), "y": m_dist(ry), "yaw": m_ang(ryaw)}
                for rx, ry, ryaw in rounded_rel
            ],
            "length_m": m_dist(exact_len),
            "sizing": {
                "entry_speed_mps": speed_meas,
                "approach_distance_m": m_dist(1.0),
                "lateral_shift_m": m_dist(0.0),
                "lane_change_count": 0,
                "recovery_distance_m": m_dist(1.0),
            },
        },
        "obstacles": [],
        "expected_behavior_sequence": list(base_scenario.get("expected_behavior_sequence", ["FOLLOW_ROUTE"])),
        "expected_trigger_components": list(base_scenario.get("expected_trigger_components", [])),
        "contact_rule": base_scenario.get("contact_rule", "no_non_ground_contact"),
        "setup_sheet": base_scenario.get("setup_sheet", "README.md#indoor-lane-circuit"),
        "run_timeout_s": {
            "value": timeout_s,
            "unit": "s",
            "provenance": "Auto-sized from planned route length and crosswalk yield margin",
            "status": "derived",
        },
    }


def render_plan_preview(scanned: ScannedMap, plan: PlannedRoute, output_path: Path) -> None:
    """Save a visual top-down PNG of the scanned track, crosswalks, waypoints, start & auto goal."""
    vis = np.full((scanned.height_px, scanned.width_px, 3), (24, 24, 24), dtype=np.uint8)
    vis[scanned.paint_mask > 0] = (205, 205, 205)
    vis[scanned.dashes_mask > 0] = (220, 190, 90)
    vis[scanned.crosswalk_mask > 0] = (0, 235, 255)

    # Detected road network in muted blue/purple.
    for ci in scanned.main_chains:
        pts = np.asarray([scanned.to_px(float(x), float(y)) for x, y in scanned.chains[ci]], dtype=np.int32)
        cv2.polylines(vis, [pts], False, (130, 95, 50), 2)
    for conn in scanned.connectors:
        pts = np.asarray([scanned.to_px(float(x), float(y)) for x, y in conn.curve], dtype=np.int32)
        cv2.polylines(vis, [pts], False, (130, 70, 120), 1)

    # Crosswalk boxes.
    for cw in scanned.crosswalks:
        box = np.asarray([scanned.to_px(x, y) for x, y in cw.corners_world], dtype=np.int32)
        cv2.polylines(vis, [box], True, (0, 255, 0), 2)

    # Planned path & waypoints.
    path_px = np.asarray([scanned.to_px(x, y) for x, y, _ in plan.waypoints_world], dtype=np.int32)
    cv2.polylines(vis, [path_px], False, (255, 220, 0), 3)
    for x, y, _ in plan.waypoints_world[::3]:
        cv2.circle(vis, scanned.to_px(x, y), 2, (255, 255, 255), -1)

    # Start (green) with heading arrow and auto-generated Goal (red ring).
    sx, sy, syaw = plan.start_pose
    sp = scanned.to_px(sx, sy)
    sp_tip = scanned.to_px(sx + 0.35 * math.cos(syaw), sy + 0.35 * math.sin(syaw))
    cv2.circle(vis, sp, 8, (0, 255, 0), -1)
    cv2.arrowedLine(vis, sp, sp_tip, (0, 255, 0), 2, tipLength=0.35)
    cv2.putText(vis, "START", (sp[0] + 10, sp[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    gx, gy, _ = plan.goal_pose
    gp = scanned.to_px(gx, gy)
    cv2.circle(vis, gp, 10, (0, 0, 255), 3)
    cv2.circle(vis, gp, 4, (0, 0, 255), -1)
    cv2.putText(vis, "AUTO GOAL", (gp[0] + 12, gp[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 80, 255), 2)

    # Header caption.
    caption = (
        f"L={plan.route_length_m:.2f}m | wpts={len(plan.waypoints_world)} | "
        f"crosswalks={len(scanned.crosswalks)} (on route: {len(plan.crosswalks_on_route)}) | "
        f"seed={plan.seed}"
    )
    cv2.rectangle(vis, (8, 8), (scanned.width_px - 8, 36), (15, 15, 15), -1)
    cv2.putText(vis, caption, (14, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA)

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), vis)


def plan_to_summary_dict(plan: PlannedRoute) -> dict[str, Any]:
    return {
        "seed": plan.seed,
        "random_start": plan.random_start,
        "start_pose_world": {
            "x_m": round(plan.start_pose[0], 4),
            "y_m": round(plan.start_pose[1], 4),
            "yaw_rad": round(plan.start_pose[2], 4),
        },
        "goal_pose_world": {
            "x_m": round(plan.goal_pose[0], 4),
            "y_m": round(plan.goal_pose[1], 4),
            "yaw_rad": round(plan.goal_pose[2], 4),
        },
        "route_length_m": round(plan.route_length_m, 4),
        "waypoint_count": len(plan.waypoints_world),
        "min_turn_radius_m": round(plan.min_turn_radius_m, 4),
        "crosswalks_on_route": plan.crosswalks_on_route,
        **plan.metadata,
    }


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--obj", type=Path, default=Path("simulation/worlds/bfmc_track.obj"))
    parser.add_argument("--seed", type=int, default=87002)
    parser.add_argument("--random-start", action="store_true")
    parser.add_argument("--preview", type=Path)
    args = parser.parse_args()

    scanned_map = scan_track_map(args.obj)
    route_plan = plan_route(
        scanned_map,
        seed=args.seed,
        random_start=args.random_start,
        start_pose_world=None if args.random_start else (-2.5413, -0.3139, -1.570796),
    )
    if args.preview:
        render_plan_preview(scanned_map, route_plan, args.preview)
    print(json.dumps(plan_to_summary_dict(route_plan), indent=2))
