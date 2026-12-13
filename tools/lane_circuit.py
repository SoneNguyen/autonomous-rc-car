"""Indoor road network. Coordinates are in metres in the Gazebo world frame."""

import math
import os
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# Each half of the 1.20 m road carries one direction of traffic.
LANE_WIDTH = 0.60
RIGHT_LANE_OFFSET = LANE_WIDTH / 2


def arc(x, y, radius, start, end):
    """Sample an arc, including both tangent points."""
    points = []
    steps = math.ceil(abs(end - start) / 3)
    for step in range(steps + 1):
        angle = math.radians(start + (end - start) * step / steps)
        points.append((x + radius * math.cos(angle), y + radius * math.sin(angle)))
    return points


def block(left, bottom, right, top, radii):
    """Trace an island counterclockwise from its southeast corner."""
    se, ne, nw, sw = radii
    points = arc(right - se, bottom + se, se, -90, 0)
    points += arc(right - ne, top - ne, ne, 0, 90)
    points += arc(left + nw, top - nw, nw, 90, 180)
    points += arc(left + sw, bottom + sw, sw, 180, 270)
    return points + [points[0]]


def centerlines():
    """Road sections between junctions, shared by the renderer and scorer."""
    for y, east, style in [(0, 5.4, "dashed"), (3.6, 5.4, "solid"), (7.2, 6.8, "dashed")]:
        west_end, east_end = (-1.65, 8.2) if y == 3.6 else (-0.85, 8.35)
        yield style, [(west_end, y), (0.65, y)]
        yield "solid" if y == 7.2 else "dashed", [(2.35, y), (east - 0.85, y)]
        yield style, [(east + 0.85, y), (east_end, y)]
    yield "solid", [(-2.5, 1.65), (-2.5, 2.75)]
    yield "solid", [(-2.5, 4.45), (-2.5, 5.55)]
    for x in (1.5, 5.4):
        yield "solid", [(x, 0.85), (x, 2.75)]
    yield "dashed", [(1.5, 4.45), (1.5, 6.35)]
    yield "solid", chicane(0)
    for x, y, angle, style in [
        (8.35, 1.65, -90, "solid"), (8.35, 5.55, 0, "dashed"),
        (-0.85, 5.55, 90, "solid"), (-0.85, 1.65, 180, "dashed")
    ]:
        yield style, arc(x, y, 1.65, angle, angle + 90)


def chicane(offset):
    """Offset the north connector normal to its two reverse curves."""
    points = []
    for i in range(25):
        t = i / 24
        angle = math.pi * t
        dx = 0.7 * math.pi * math.sin(angle)
        scale = offset / math.hypot(dx, 2.1)
        points.append((6.1 - 0.7 * math.cos(angle) + scale * 2.1,
                       4.35 + 2.1 * t - scale * dx))
    return points


def roundabout_edges():
    """Tangent fillets between the three approaches and the 1 m radius ring."""
    # The entry and ring paths both have radius 1 m. Their centres form
    # equilateral triangles with the roundabout's centre at (10, 3.6).
    reach = math.sqrt(3)
    south = arc(10 - reach, 2.6, 0.4, 90, 30)
    south += arc(10, 3.6, 1.6, 210, 240)
    south += arc(9, 3.6 - reach, 0.4, 60, 0)
    north = [(x, 7.2 - y) for x, y in south]
    outside = arc(11, 3.6 - reach, 0.4, 180, 120)
    outside += arc(10, 3.6, 1.6, -60, 60)
    outside += arc(11, 3.6 + reach, 0.4, -120, -180)
    return south, north, outside


def islands():
    # Separate the six blocks by 1.2 m of road.
    south, north, _ = roundabout_edges()
    yield block(-1.9, 0.6, 0.9, 3, (0.55, 0.55, 0.55, 1.05))
    yield block(2.1, 0.6, 4.8, 3, (0.55, 0.55, 0.55, 0.55))
    lower_east = arc(8.35, 1.65, 1.05, -90, 0) + south[::-1]
    lower_east += arc(6.55, 2.45, 0.55, 90, 180) + arc(6.55, 1.15, 0.55, 180, 270)
    yield lower_east + [lower_east[0]]
    yield block(-1.9, 4.2, 0.9, 6.6, (0.55, 0.55, 1.05, 0.55))

    # The upper two islands share the staggered connector's curved edges.
    west = arc(4.65, 4.35, 0.15, -90, 0) + chicane(-0.6)
    west += arc(6.05, 6.45, 0.15, 0, 90)
    west += arc(2.65, 6.05, 0.55, 90, 180) + arc(2.65, 4.75, 0.55, 180, 270)
    yield west + [west[0]]
    east = north + arc(8.35, 5.55, 1.05, 0, 90)
    east += arc(7.55, 6.45, 0.15, 90, 180) + chicane(0.6)[::-1]
    east += arc(6.15, 4.35, 0.15, 180, 270)
    yield east + [east[0]]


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
    _, _, outside = roundabout_edges()
    perimeter = arc(8.35, 1.65, 2.25, -90, 0) + outside
    perimeter += arc(8.35, 5.55, 2.25, 0, 90)
    perimeter += arc(-0.85, 5.55, 2.25, 90, 180) + arc(-0.85, 1.65, 2.25, 180, 270)
    perimeter.append(perimeter[0])
    return [perimeter, arc(10, 3.6, 0.4, 0, 360), *islands()]


PARKING = [(-1.1, 3, -1, 3), (2.75, 6.6, -1, 5), (6.7, 0.6, 1, 3)]


def paint_road():
    """Bake the asphalt, pavement, grass and parking pads into one texture."""
    scale = 250
    rng = np.random.default_rng(87002)
    width, height = round(15.9 * scale), round(9.6 * scale)

    def pixel(point):
        x, y = point
        return round((x + 3.7) * scale), round((8.4 - y) * scale)

    image = np.full((height, width, 3), (64, 60, 54), np.uint8)
    # Pebbled asphalt, pale concrete paths, paired curb stones and planted beds.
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

    for x, y, direction, count in PARKING:
        cv2.rectangle(image, pixel((x - .045, y)), pixel((x + .48 * count + .045, y + direction * .81)),
                      (87, 82, 74), -1)
        for i in range(count):
            cx = x + .48 * i + .24
            cy = y + direction * .62
            cv2.rectangle(image, pixel((cx - .13, cy - .025)), pixel((cx + .13, cy + .025)),
                          (51, 180, 229), -1)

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

    for x, y, direction, count in PARKING:
        for i in range(count + 1):
            bx = x + i * 0.48
            stripe((bx, y), (bx, y + direction * 0.75), 0.024)
        stripe((x, y + direction * 0.75), (bx, y + direction * 0.75), 0.024)

    for x, y, angle in [(0.35, 3.6, 0), (5.4, 2.45, 90), (7.9, 7.2, 180), (1.5, 6.04, 90)]:
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))

        def local(u, v):
            return x + c * u - s * v, y + s * u + c * v

        for i in range(9):
            offset = (i - 4) * 0.125
            stripe(local(-0.16, offset), local(0.16, offset), 0.067)
        stripe(local(-0.32, -0.55), local(-0.32, -0.04), 0.05)

    start_y = -RIGHT_LANE_OFFSET
    for y in (start_y - 0.24, start_y + 0.24):
        stripe((-0.5, y), (0.28, y))
    stripe((-0.5, start_y - 0.24), (-0.5, start_y + 0.24))

    # A checkerboard spans the start lane just beyond the staging box.
    for row in range(6):
        for col in range(7):
            if (row + col) % 2 == 0:
                x = 0.36 + row * 0.065
                y = start_y + (col - 3) * 0.065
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
    road.append(ET.fromstring("""
      <visual name="landscaping">
        <visibility_flags>2</visibility_flags>
        <geometry><mesh><uri>model://rc_car/circuit_scenery.glb</uri></mesh></geometry>
      </visual>"""))
    # Fixed green signals mark the approaches. They have no collision geometry.
    for i, (x, y, yaw) in enumerate([(0.6, 4.5, 0), (4.45, 4.55, 90), (2.3, 6.4, 90), (7.57, 6.39, 180)]):
        signal = ET.SubElement(world, "model", name=f"signal_{i}")
        ET.SubElement(signal, "static").text = "true"
        ET.SubElement(signal, "pose").text = f"{x} {y} 0 0 0 {math.radians(yaw)}"
        link = ET.SubElement(signal, "link", name="post")
        for part, pose, size, color in [
            ("base", "0 0 0.015", "0.12 0.12 0.03", "0.09 0.09 0.09"),
            ("pole", "0 0 0.14", "0.025 0.025 0.28", "0.15 0.15 0.15"),
            ("housing", "0 0 0.34", "0.055 0.09 0.2", "0.02 0.02 0.02"),
            ("red", "-0.03 0 0.40", "0.01 0.044 0.044", "0.14 0.04 0.04"),
            ("amber", "-0.03 0 0.34", "0.01 0.044 0.044", "0.14 0.1 0.03"),
            ("green", "-0.03 0 0.28", "0.01 0.044 0.044", "0.05 0.95 0.28"),
        ]:
            visual = ET.SubElement(link, "visual", name=part)
            ET.SubElement(visual, "pose").text = pose + " 0 0 0"
            box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
            ET.SubElement(box, "size").text = size
            material = ET.SubElement(visual, "material")
            for tag in ("ambient", "diffuse"):
                ET.SubElement(material, tag).text = color + " 1"
