"""Indoor running-track loop. Coordinates are in metres in the Gazebo world frame."""

import math
import os
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# Each half of the 1.20 m road carries one direction of traffic.
LANE_WIDTH = 0.60
RIGHT_LANE_OFFSET = LANE_WIDTH / 2

# Stadium (running-track) oval parameters: two 7.0 m straights connected by
# 180-degree semicircles of centerline radius 2.50 m.
STRAIGHT_START_X = 0.0
STRAIGHT_END_X = 7.0
TRACK_CENTER_Y = 2.5
CENTERLINE_RADIUS = 2.5


def arc(x, y, radius, start, end):
    """Sample an arc, including both tangent points."""
    points = []
    steps = math.ceil(abs(end - start) / 3)
    for step in range(steps + 1):
        angle = math.radians(start + (end - start) * step / steps)
        points.append((x + radius * math.cos(angle), y + radius * math.sin(angle)))
    return points


def _stadium_loop(radius):
    """Trace a closed stadium oval counterclockwise from the bottom-left tangent."""
    points = [(STRAIGHT_START_X, TRACK_CENTER_Y - radius)]
    points += arc(STRAIGHT_END_X, TRACK_CENTER_Y, radius, -90, 90)
    points += arc(STRAIGHT_START_X, TRACK_CENTER_Y, radius, 90, 270)
    return points + [points[0]]


def centerlines():
    """Road sections around the loop, shared by the renderer and scorer."""
    r = CENTERLINE_RADIUS
    yield "dashed", [(STRAIGHT_START_X, 0.0), (STRAIGHT_END_X, 0.0)]
    yield "dashed", arc(STRAIGHT_END_X, TRACK_CENTER_Y, r, -90, 90)
    yield "dashed", [(STRAIGHT_END_X, 2 * r), (STRAIGHT_START_X, 2 * r)]
    yield "dashed", arc(STRAIGHT_START_X, TRACK_CENTER_Y, r, 90, 270)


def paint_segments(points, dashed):
    """Split continuous polylines at dash boundaries, keeping phase through bends."""
    distance = 0
    for start, end in zip(points, points[1:]):
        length = math.dist(start, end)
        if length < 1e-6:
            continue
        if not dashed:
            yield start, end
            continue
        dx, dy = ((b - a) / length for a, b in zip(start, end))
        for i in range(int(distance / 0.48), math.ceil((distance + length) / 0.48)):
            a = max(0, i * 0.48 - distance)
            b = min(length, i * 0.48 + 0.24 - distance)
            if b > a + 1e-6:
                yield (start[0] + dx * a, start[1] + dy * a), (start[0] + dx * b, start[1] + dy * b)
        distance += length


def boundaries():
    """Outer perimeter and inner infield island separated by 1.20 m of road."""
    return [
        _stadium_loop(CENTERLINE_RADIUS + LANE_WIDTH),
        _stadium_loop(CENTERLINE_RADIUS - LANE_WIDTH),
    ]


def paint_road():
    """Bake the asphalt, concrete curbs, and infield grass into one texture."""
    scale = 250
    rng = np.random.default_rng(87002)
    width, height = round(15.9 * scale), round(9.6 * scale)

    def pixel(point):
        x, y = point
        return round((x + 3.7) * scale), round((8.4 - y) * scale)

    image = np.full((height, width, 3), (64, 60, 54), np.uint8)
    # Pebbled asphalt, pale concrete paths, paired curb stones and planted infield.
    outlines = [np.array([pixel(p) for p in line], np.int32) for line in boundaries()]
    for i, outline in enumerate(outlines):
        mask = np.zeros((height, width), np.uint8)
        cv2.fillPoly(mask, [outline], 255)
        if i == 0:
            mask = cv2.bitwise_not(mask)
        distance = cv2.distanceTransform(mask, cv2.DIST_L2, 3)
        image[distance > 12] = (102, 103, 98)
        image[distance > 25] = (166, 175, 178)
        if i:
            image[distance > 49] = (95, 118, 102)
            image[distance > 54] = (62, 103, 73)

    grain = rng.normal(0, 6, (height, width)).astype(np.int16)
    for channel in range(3):
        image[:, :, channel] = np.clip(image[:, :, channel] + grain, 0, 255)
    return image


def road_mesh():
    """Put paint in a second material batch to keep distant markings sharp."""
    obj = [
        "mtllib lane_mat.mtl", "usemtl asphalt",
        "v -3.7 -1.2 0.002", "v 12.2 -1.2 0.002", "v 12.2 8.4 0.002", "v -3.7 8.4 0.002",
        "vt 0 0", "vt 1 0", "vt 1 1", "vt 0 1", "vn 0 0 1",
        "f 1/1/1 2/2/1 3/3/1", "f 1/1/1 3/3/1 4/4/1", "usemtl paint",
    ]

    def stripe(start, end, width=0.032):
        dx, dy = end[0] - start[0], end[1] - start[1]
        scale = width / (2 * math.hypot(dx, dy))
        for (x, y), sign in [(start, -1), (end, -1), (end, 1), (start, 1)]:
            obj.append(f"v {x - sign * dy * scale:.6f} {y + sign * dx * scale:.6f} 0.004")
        obj.extend(("f -4//1 -3//1 -2//1", "f -4//1 -2//1 -1//1"))

    for edge in boundaries():
        for start, end in paint_segments(edge, False):
            stripe(start, end)
    for style, points in centerlines():
        for start, end in paint_segments(points, style == "dashed"):
            stripe(start, end)

    start_y = -RIGHT_LANE_OFFSET
    for y in (start_y - 0.24, start_y + 0.24):
        stripe((-0.5, y), (0.28, y))
    stripe((-0.5, start_y - 0.24), (-0.5, start_y + 0.24))

    # A checkerboard spans the start lane just beyond the staging box.
    for row in range(6):
        for col in range(7):
            if (row + col) % 2 == 0:
                x = 0.36 + row * 0.065
                y = start_y - 0.195 + col * 0.065
                stripe((x, y), (x + 0.06, y), 0.065)

    return "\n".join(obj) + "\n"


def _publish_asset(path, data):
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        stream.write(data)
    os.replace(stream.name, path)


def build_mat(world, output_dir):
    road = world.find("model[@name='course_road']/link")
    output_dir.mkdir(parents=True, exist_ok=True)
    ok, texture = cv2.imencode(".jpg", paint_road(), [cv2.IMWRITE_JPEG_QUALITY, 91])
    if not ok:
        raise RuntimeError("Could not encode the circuit texture")
    _publish_asset(output_dir / "lane_circuit.jpg", texture.tobytes())
    _publish_asset(output_dir / "lane_mat.mtl", (
        "newmtl asphalt\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd lane_circuit.jpg\n"
        "newmtl paint\nKa 0.9 0.91 0.89\nKd 0.9 0.91 0.89\nKs 0 0 0\n"
    ).encode())
    _publish_asset(output_dir / "lane_mat.obj", road_mesh().encode())
    road.append(ET.fromstring("""
      <visual name="asphalt">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>lane_mat.obj</uri></mesh></geometry>
      </visual>"""))
