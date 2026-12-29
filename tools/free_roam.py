"""Directed right lanes and a bounded, rolling path for interactive driving."""

from collections import defaultdict
import math
import random

import cv2
import numpy as np

from lane_circuit import arc, boundaries, chicane, PARKING, RIGHT_LANE_OFFSET
from recovery import Recovery


def sample(polyline, spacing=0.055):
    """Resample without duplicating the common endpoints of adjoining arcs."""
    xy = np.asarray(polyline, float)
    lengths = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    s = np.linspace(0, lengths[-1], max(2, math.ceil(lengths[-1] / spacing) + 1))
    return np.column_stack([np.interp(s, lengths, axis) for axis in xy.T])


def lanes():
    """Connect one-way road sections at tangent points, including the ring."""
    # Ports face out from each junction, ordered east, north, west, south.
    centers = dict(L=(-2.5, 3.6), B=(1.5, 0), C=(5.4, 0), D=(1.5, 3.6),
                   E=(5.4, 3.6), F=(1.5, 7.2), G=(6.8, 7.2))
    roads = [('L0', 'D2'), ('D0', 'E2'), ('B0', 'C2'), ('B1', 'D3'),
             ('D1', 'F3'), ('C1', 'E3'), ('F0', 'G2'), ('E1', 'G3'),
             ('L3', 'B2'), ('F2', 'L1'), ('C0', 'S'), ('E0', 'W'), ('G0', 'N')]
    r = RIGHT_LANE_OFFSET
    ports = defaultdict(list)
    ends = {}
    for pair in roads:
        for port in pair:
            if len(port) == 1:
                continue
            junction, facing = port
            ports[junction].append(port)
            v = np.array([(1, 0), (0, 1), (-1, 0), (0, -1)][int(facing)])
            normal = np.array([v[1], -v[0]])
            trim = 0.75 if port in ('E1', 'G3') else 1.15
            point = centers[junction] + trim * v
            ends[port] = (point - r * normal, point + r * normal, v, trim)

    # A junction arc begins at the incoming lane and ends on the outgoing
    # right lane. The two staggered ports use shorter tangents at the S-bend.
    for group in ports.values():
        for src in group:
            a, _, v, t1 = ends[src]
            for dst in group:
                if src == dst:
                    continue
                _, b, w, t2 = ends[dst]
                if np.array_equal(v, -w):
                    pts = [a, b]
                else:
                    sign = v[1]*w[0] - v[0]*w[1]
                    k = 0.552285  # cubic quarter circle
                    c = a - k * (t1 + sign*r) * v
                    d = b - k * (t2 + sign*r) * w
                    pts = [(1-t)**3*a + 3*t*(1-t)**2*c + 3*t*t*(1-t)*d + t**3*b
                           for t in np.linspace(0, 1, 24)]
                yield src+'i', dst+'o', sample(pts)

    # Relative rotation from the west approach, counterclockwise.
    rotation = {'W': 0, 'S': 90, 'N': -90}
    reach = math.sqrt(3)

    def rotate(points, port):
        theta = math.radians(rotation[port])
        c, s = math.cos(theta), math.sin(theta)
        return [(10 + c*x - s*y, 3.6 + s*x + c*y) for x, y in points]

    for src in rotation:
        entry = rotate(arc(-reach, -1, 1-r, 90, 30), src)
        leave = rotate(arc(-reach, 1, 1-r, -30, -90), src)
        ends[src] = (entry[0], leave[-1], None, None)
        for dst in rotation:
            if dst == src:
                continue
            first = 210 + rotation[src]
            last = 150 + rotation[dst]
            ring = arc(10, 3.6, 1+r, first, first + (last-first) % 360)
            exit_arc = rotate(arc(-reach, 1, 1-r, -30, -90), dst)
            yield src+'i', dst+'o', sample(entry + ring + exit_arc)

    corners = {'L3': (-0.85, 1.65, 180), 'F2': (-0.85, 5.55, 90),
               'C0': (8.35, 1.65, -90), 'G0': (8.35, 5.55, 0)}
    for src, dst in roads:
        for forward in (True, False):
            a, b = (src, dst) if forward else (dst, src)
            via = []
            if src in corners:
                x, y, angle = corners[src]
                ccw = forward != (src == 'G0')
                via = arc(x, y, 1.65 + (r if ccw else -r), angle, angle+90)
                if not ccw:
                    via.reverse()
            elif src == 'E1':
                via = chicane(r if forward else -r)
                if not forward:
                    via.reverse()
            yield a+'o', b+'i', sample([ends[a][1], *via, ends[b][0]])


class Network:
    def __init__(self, rng=None):
        self.rng = rng or random.Random()
        self.edges = list(lanes())
        self.outgoing = defaultdict(list)
        for i, (start, _, _) in enumerate(self.edges):
            self.outgoing[start].append(i)
        # Clearance to the actual painted curbs, including traffic islands.
        road = np.zeros((960, 1590), np.uint8)
        for i, line in enumerate(boundaries()):
            contour = np.rint((np.array(line) + (3.7, 1.2))*100).astype(np.int32)
            cv2.fillPoly(road, [contour], int(i == 0))
        self.clearance = cv2.distanceTransform(road, cv2.DIST_L2, 5) / 100

        # Include the parking bays for manoeuvres only, not normal lane passing.
        for x, y, direction, count in PARKING:
            u, v = round((x+3.7)*100), round((y+1.2)*100)
            cv2.rectangle(road, (u, v), (u+48*count, v+direction*79), 1, -1)
        self.recovery = Recovery(self.edges, road)
        self.recovering = False

    def rejoin(self):
        self.recovering = True
        self.recovery.start()

    def nearest(self, x, y, heading=None):
        """Prefer a matching direction within the same two-lane street."""
        def closest(edge):
            points = self.edges[edge][2]
            dist = np.sum((points[:-1] - (x, y))**2, axis=1)
            if heading is not None:
                # Heading breaks ties where several junction paths overlap.
                dx, dy = np.diff(points, axis=0).T
                dist += .42 * (1. - np.cos(np.arctan2(dy, dx) - heading))
            i = int(dist.argmin())
            return dist[i], edge, i
        _, edge, index = min(closest(i) for i in range(len(self.edges)))
        points = self.edges[edge][2]
        dx, dy = points[index+1] - points[index]
        return edge, index, (*points[index], math.atan2(dy, dx))

    def reset(self, edge, index):
        self.recovering = False
        _, self.end, points = self.edges[edge]
        self.path = points[index:]
        self.offset = 0.
        self.merging = False
        self.hold_until = 0.
        self.extend()

    def extend(self):
        while len(self.path) < 85:
            k = self.rng.choice(self.outgoing[self.end])
            _, self.end, pts = self.edges[k]
            self.path = np.vstack((self.path, pts[1:]))

    def target(self, pose, hits, now, speed_mps=0.):
        """Follow the selected lane, checking detours in road coordinates."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        if self.recovering:
            command = self.recovery.target(pose, hits, now, abs(speed_mps))
            if command is not None:
                return command
            self.reset(*self.nearest(*pose)[:2])
        # Search locally so a nearby crossing cannot steal the car's route.
        i = int(np.argmin(np.sum((self.path[:13] - (x, y))**2, axis=1)))
        error = math.dist(self.path[i], (x, y))
        if error < .10:
            self.merging = False
        if error > (.85 if self.offset or self.merging else .32):
            self.rejoin()
            return 0., 0., "BRAKING"
        self.path = self.path[i:]
        self.extend()
        path = self.path[:50]
        diff = np.diff(path, axis=0)
        length = np.linalg.norm(diff, axis=1)
        along = np.r_[0., np.cumsum(length)]
        normal = np.column_stack((-diff[:, 1], diff[:, 0])) / length[:, None]
        speed, state = 0.35, "CRUISE"
        if self.offset and now > self.hold_until:
            self.merging = error >= .10
            self.offset = 0.
        if len(hits):
            # Filter to nearby forward returns before comparing candidate paths.
            pts = np.asarray(hits)
            pts = pts[(pts[:, 0] > 0) & (np.linalg.norm(pts, axis=1) < 2.1)]
            pts = pts @ np.array([[c, s], [-s, c]]) + (x, y)
            if len(pts):
                def blocked(offset):
                    # Blend into the passing lane over a metre.
                    f = np.clip(along[:-1]/1.05, 0, 1)
                    shift = f*f*(3-2*f)
                    lateral = np.dot((x, y) - path[0], normal[0])
                    curve = path[:-1] + normal*(lateral + (offset-lateral)*shift)[:, None]
                    uv = np.rint((curve + (3.7, 1.2))*100).astype(int)
                    if np.any(uv < 0) or np.any(uv >= self.clearance.shape[::-1]):
                        return True
                    if np.min(self.clearance[uv[:, 1], uv[:, 0]]) < .175:
                        return True
                    return np.any(np.sum((curve[:, None]-pts)**2, axis=2) < .205**2)

                if blocked(self.offset):
                    choice = next((v for v in (.43, .59, -.11, 0.) if not blocked(v)), None)
                    if choice is None:
                        # If a close obstacle leaves no forward turn, check
                        # whether backing out makes a detour possible.
                        if np.any(np.sum((pts-(x, y))**2, axis=1) < .80**2):
                            self.rejoin()
                        return 0., 0., "BLOCKED"
                    self.offset = choice
                if self.offset and np.any(np.sum((path[:, None]-pts)**2, axis=2) < .245**2):
                    self.hold_until = now + 2.2
        if self.offset:
            speed, state = .22, "PASSING"
        elif self.merging:
            speed, state = .22, "MERGING"
        # Slow through tight bends and aim from the rear axle.
        if np.linalg.norm(normal[0]-normal[12]) > .65:
            speed = min(speed, .22)
        j = np.searchsorted(along, .48)
        aim = path[j] + self.offset * normal[j]
        dx, dy = aim - (x, y) + .135*np.array([c, s])
        curvature = 2*(c*dy - s*dx) / max(.01, dx*dx + dy*dy)
        return speed, math.atan(.27*curvature), state
