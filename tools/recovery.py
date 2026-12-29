"""Short, collision-checked Ackermann manoeuvres from an arbitrary road pose."""

import math

import cv2
import numpy as np


WHEELBASE = .27
STEP = .16
# The car's origin is midway between axles. Sample each steering arc every 4 cm.
CURVATURE = np.tile(np.array([0., 1.64, -1.64, .82, -.82]), 2)
GEAR = np.repeat([1., -1.], 5)


def sweep(poses, curvature, distance):
    """Integrate the bicycle model at the rear axle, return chassis poses."""
    x, y, a = poses.T[:, :, None]
    turn = curvature[:, None] * distance
    b = a + turn
    chord = distance * np.sinc(turn / (2 * np.pi))
    x = x + chord * np.cos(a + turn/2) + WHEELBASE/2 * (np.cos(b) - np.cos(a))
    y = y + chord * np.sin(a + turn/2) + WHEELBASE/2 * (np.sin(b) - np.sin(a))
    return np.stack((x, y, b), axis=-1)


def body_points(poses):
    """Three overlapping disks cover the .38 x .22 m chassis."""
    x, y, yaw = np.moveaxis(poses, -1, 0)[..., None]
    offsets = np.array([-.135, 0., .135])
    return x + offsets * np.cos(yaw), y + offsets * np.sin(yaw)


def world_hits(pose, hits):
    points = np.asarray(hits, dtype=float).reshape(-1, 2)
    points = points[np.sum(points**2, axis=1) < 3.2**2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


def features(poses):
    x, y, yaw = poses.T
    return np.column_stack((x, y, .66*np.cos(yaw), .66*np.sin(yaw))).astype(np.float32)


class Recovery:
    def __init__(self, edges, road):
        # Negative values let a car straddling a curb move back onto asphalt
        # without permitting an excursion farther onto the pavement.
        self.margin = (cv2.distanceTransform(road, cv2.DIST_L2, 5) -
                       cv2.distanceTransform(1-road, cv2.DIST_L2, 5)) / 100
        samples = []
        for _, _, line in edges:
            dx, dy = np.diff(line, axis=0).T
            samples.append(np.column_stack((line[:-1], np.arctan2(dy, dx))))
        self.lanes = features(np.vstack(samples))
        self.start()

    def start(self):
        self.steps = []
        self.retry_at = 0.
        self.stop_until = 0.
        self.last_gear = 0
        self.deadline = None

    def on_surface(self, x, y):
        u, v = round((x+3.7)*100), round((y+1.2)*100)
        h, w = self.margin.shape
        return 0 <= u < w and 0 <= v < h and self.margin[v, u] > 0

    def clearance(self, poses):
        x, y = body_points(poses)
        u = np.rint((x+3.7)*100).astype(int)
        v = np.rint((y+1.2)*100).astype(int)
        h, w = self.margin.shape
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        return np.where(inside, self.margin[v.clip(0, h-1), u.clip(0, w-1)], -np.inf).min(axis=-1)

    def plan(self, pose, points):
        """Beam search over short forward/reverse arcs toward any aligned right lane."""
        local = self.lanes[np.sum((self.lanes[:, :2]-pose[:2])**2, axis=1) < 3.2**2]
        if not len(local):
            return None
        states = np.array([pose])
        if self.clearance(states)[0] < -.42:
            return None
        paths = [[]]
        costs = np.zeros(1)
        gears = np.zeros(1)
        # Use a local distance field for the current scan, including rear returns.
        obstacle = None
        if len(points):
            mask = np.ones((701, 701), np.uint8)
            u, v = np.rint((points-pose[:2])*100).astype(int).T + 350
            mask[v, u] = 0
            obstacle = cv2.distanceTransform(mask, cv2.DIST_L2, 5)

        def gap_cm(poses):
            x, y = body_points(poses)
            u = np.rint((x-pose[0])*100).astype(int) + 350
            v = np.rint((y-pose[1])*100).astype(int) + 350
            return obstacle[v, u].min(axis=-1)

        def lane_error(states):
            distances, _ = cv2.batchDistance(features(states), local, cv2.CV_32F,
                                             normType=cv2.NORM_L2, K=1)
            return distances[:, 0]

        error = lane_error(states)
        for _ in range(16):
            # Match pose and heading together. At a junction this permits
            # any feasible exit, including one other than the original route.
            ready = (error < .112) & (self.clearance(states) > .16)
            if obstacle is not None:
                ahead = sweep(states, np.zeros(len(states)), np.arange(0., .73, .12))
                ready &= gap_cm(ahead).min(axis=1) >= 17
            if ready.any():
                return paths[int(np.argmin(np.where(ready, costs+error, np.inf)))]

            parent = np.repeat(np.arange(len(states)), len(GEAR))
            action = np.tile(np.arange(len(GEAR)), len(states))
            gear = GEAR[action]
            arcs = sweep(states[parent], CURVATURE[action],
                         gear[:, None] * np.linspace(STEP/4, STEP, 4))
            space = self.clearance(arcs)
            floor = np.minimum(.13, self.clearance(states)[parent])
            valid = (space.min(axis=1) >= floor-.006) & (space[:, -1] >= floor)
            if obstacle is not None:
                # A tight drop may already violate the comfort margin. Only
                # admit arcs that increase the gap until it is restored.
                initial = gap_cm(states)[parent]
                valid &= gap_cm(arcs).min(axis=1) >= np.minimum(17, initial+1)
            if not valid.any():
                return None
            parent, action, gear = parent[valid], action[valid], gear[valid]
            states = arcs[valid, -1]
            change = (gears[parent] != 0) & (gear != gears[parent])
            costs = costs[parent] + STEP + .04*(gear < 0) + .24*change
            costs += .012*np.abs(CURVATURE[action]) + .4*np.maximum(0, .16-space[valid, -1])
            # Keep different positions and headings alive, including reverse
            # options that initially point away from a nearby lane.
            error = lane_error(states)
            order = np.argsort(costs + 1.7*error)
            cell = np.rint(features(states) / [.085, .085, .09, .09]).astype(int)
            _, first = np.unique(np.column_stack((cell, gear))[order], axis=0, return_index=True)
            keep = order[np.sort(first)[:64]]
            paths = [paths[parent[k]] + [(states[k], int(action[k]))] for k in keep]
            states, costs, gears, error = states[keep], costs[keep], gear[keep], error[keep]
        return None

    def target(self, pose, hits, now, speed):
        """Track the plan with pose feedback. Recheck live scans before each move."""
        if now < self.retry_at:
            return 0., 0., "BLOCKED"
        if now < self.stop_until:
            return 0., 0., "BRAKING"
        if not self.steps:
            if speed > .025:
                return 0., 0., "BRAKING"
            steps = self.plan(pose, world_hits(pose, hits))
            if steps is None:
                self.retry_at = now + .65
                return 0., 0., "BLOCKED"
            if not steps:
                return None
            self.steps = steps
            self.deadline = now + 2.5
        end, action = self.steps[0]
        gear = GEAR[action]
        if self.last_gear != gear and speed > .025:
            return 0., 0., "BRAKING"
        self.last_gear = gear
        yaw = pose[2]
        remaining = gear * ((end[0]-pose[0])*math.cos(yaw) + (end[1]-pose[1])*math.sin(yaw))
        another = len(self.steps) > 1 and GEAR[self.steps[1][1]] == gear
        if remaining < (.01 if another else .045):
            self.steps.pop(0)
            self.deadline = now + 2.5
            if not another:
                self.stop_until = now + .35
                return 0., 0., "BRAKING"
            return self.target(pose, hits, now, speed)
        curvature = CURVATURE[action]
        if now > self.deadline or remaining > .27:
            self.steps.clear()
            return 0., 0., "BRAKING"
        if len(hits):
            look = sweep(np.zeros((1, 3)), np.array([curvature]), gear*np.array([0., .04, .08, .12]))
            x, y = body_points(look[0])
            pts = np.asarray(hits)
            gap = np.sqrt(((x[..., None]-pts[:, 0])**2 + (y[..., None]-pts[:, 1])**2).min(axis=(1, 2)))
            if gap[1:].min() < min(.15, gap[0]+.005):
                self.steps.clear()
                self.retry_at = now + .35
                return 0., 0., "BLOCKED"
        error = math.remainder(end[2]-yaw - gear*remaining*curvature, math.tau)
        steering = math.atan(WHEELBASE * (curvature + gear*4*error))
        return gear*.16, max(-.45, min(.45, steering)), "REVERSING" if gear < 0 else "REJOINING"
