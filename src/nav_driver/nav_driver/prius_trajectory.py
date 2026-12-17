"""Build and validate a low-speed trajectory for the Baylands Prius."""

import math

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep


WHEELBASE = 2.86
STEERING_LIMIT = 0.5
# Limit centerline curvature by the inner steering knuckle (1.52 m kingpin track).
MAX_CURVATURE = 1 / (WHEELBASE / math.tan(STEERING_LIMIT) + 1.52 / 2)
SAMPLE_SPACING = 0.18
BODY = np.array([[2.38, .98], [2.38, -.98], [-2.34, -.98], [-2.34, .98]])


class TrajectoryError(ValueError):
    def __init__(self, message, point):
        super().__init__(message)
        self.point = tuple(point)


def rounded_path(vertices, reach, circular=False):
    """Round each polyline corner with a tangent cubic, keeping the endpoints."""
    result = [vertices[0]]

    def line_to(target):
        origin = result[-1]
        length = np.linalg.norm(target - origin)
        count = math.ceil(length / SAMPLE_SPACING)
        result.extend(origin + (target - origin) * (i / count) for i in range(1, count + 1))

    for a, b, c in zip(vertices, vertices[1:], vertices[2:]):
        incoming, outgoing = b - a, c - b
        before, after = np.linalg.norm(incoming), np.linalg.norm(outgoing)
        length = min(reach, before * .46, after * .46)
        p = b - length * incoming / before
        q = b + length * outgoing / after
        line_to(p)
        incoming_unit, outgoing_unit = incoming / before, outgoing / after
        turn = math.atan2(
            incoming_unit[0] * outgoing_unit[1] - incoming_unit[1] * outgoing_unit[0],
            np.dot(incoming_unit, outgoing_unit),
        )
        if circular and .001 < abs(turn) < math.pi - .001:
            radius = length / math.tan(turn / 2)
            normal = np.array([-incoming_unit[1], incoming_unit[0]])
            center = p + radius * normal
            radial = p - center
            count = max(3, math.ceil(abs(radius * turn) / SAMPLE_SPACING))
            for i in range(1, count):
                angle = turn * (i / count)
                cos, sin = math.cos(angle), math.sin(angle)
                result.append(center + np.array([
                    radial[0] * cos - radial[1] * sin, radial[0] * sin + radial[1] * cos,
                ]))
            result.append(q)
            continue
        count = max(3, math.ceil(2 * length / SAMPLE_SPACING))
        for i in range(1, count + 1):
            t = i / count
            # Tangency to each polyline leg and a smooth, monotone corner blend.
            u = 1 - t
            result.append(u**3 * p + 3 * u*u*t * (p + b) / 2
                          + 3 * u*t*t * (q + b) / 2 + t**3 * q)
    line_to(vertices[-1])
    return np.array(result)


def clearance_polygon(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return Polygon(BODY @ np.array([[c, s], [-s, c]]) + (x, y))


def build_trajectory(router, route):
    route_sections = [step.section for step in route.steps if step.action != 'STOP']
    # Close centimetre-scale digitization seams. Do not enlarge the exterior road edge.
    road = unary_union([router.regions[key] for key in route_sections]).buffer(.025).buffer(-.025)
    covers = prep(road.buffer(.002)).covers
    vertices = [np.array(route.points[0])]
    for point in route.points[1:-1]:
        if np.linalg.norm(point - vertices[-1]) >= .35 and math.dist(point, route.points[-1]) >= .35:
            vertices.append(np.array(point))
    if math.dist(vertices[0], route.points[-1]) < 2:
        raise ValueError(f'{route_sections[0]}: select endpoints at least 2 m apart for autonomous driving.')
    vertices.append(np.array(route.points[-1]))

    def section_at(point):
        xy = Point(point)
        return min(route_sections, key=lambda key: router.regions[key].distance(xy))

    problem = TrajectoryError(f'{route_sections[0]}: no drivable corridor.', vertices[0])
    best_score = math.inf

    def visits_sections(xy):
        # A shortcut through the union must still visit the prescribed sections in order.
        remaining = iter(prep(router.regions[key].buffer(.002)) for key in route_sections)
        section = next(remaining, None)
        for point in xy:
            if section is not None and section.covers(Point(point)):
                section = next(remaining, None)
        return section is None

    candidates = [(inset, reach, False, 0)
                  for inset, reach in ((1.65, 9), (1.45, 9), (1.20, 9), (0, 9), (0, 5), (0, 3))]
    candidates.extend((inset, reach, True, tolerance)
                      for tolerance in (0, .55, 1.2, 2.5, 5., 8.)
                      for inset in (1.65, 1.2, 0) for reach in (18, 7, 3))
    # Long shared boundaries can put the nominal crossing beyond the goal.
    # Only accept a direct connection if it fits and still visits each routed section.
    candidates.append((0, 0, True, None))
    for inset, reach, circular, tolerance in candidates:
        interior = road.buffer(-inset)
        if interior.is_empty:
            continue
        adjusted = [vertices[0]]
        for point in vertices[1:-1]:
            shifted = np.array(nearest_points(Point(point), interior)[1].coords[0])
            if np.linalg.norm(shifted - adjusted[-1]) > .25 and math.dist(shifted, vertices[-1]) > .25:
                adjusted.append(shifted)
        adjusted.append(vertices[-1])
        if tolerance is None:
            adjusted = [vertices[0], vertices[-1]]
        elif tolerance:
            adjusted = np.asarray(LineString(adjusted).simplify(tolerance).coords)
        xy = rounded_path(adjusted, reach, circular=circular)
        arclength = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        direction = np.gradient(xy, arclength, axis=0)
        yaw = np.unwrap(np.arctan2(direction[:, 1], direction[:, 0]))
        curvature = np.gradient(yaw, arclength)
        clearance = [index for index, ((x, y), angle) in enumerate(zip(xy, yaw))
                     if not covers(clearance_polygon(x, y, angle))]
        peak = int(np.argmax(np.abs(curvature)))
        steering = abs(curvature[peak]) / (MAX_CURVATURE * .88)
        if not clearance and steering <= 1 and (not circular or visits_sections(xy)):
            speed = np.minimum(1.0, np.sqrt(.10 / np.maximum(np.abs(curvature), 1e-5)))
            speed = np.minimum(speed, np.sqrt(2 * .38 * (arclength[-1] - arclength)))
            for i in range(len(speed) - 2, -1, -1):
                speed[i] = min(speed[i], math.sqrt(speed[i+1]**2 + .76 * (arclength[i+1] - arclength[i])))
            return np.column_stack((arclength, xy, yaw, curvature, speed)).tolist()
        score = max(1., steering) + len(clearance) * .08
        if score < best_score:
            best_score = score
            index = peak if steering > 1 else clearance[0] if clearance else 0
            x, y = xy[index]
            if steering > 1:
                reason = (f'Turn radius {1 / abs(curvature[peak]):.1f} m; '
                          f'at least {1 / (MAX_CURVATURE * .88):.1f} m is required for tracking.')
            elif clearance:
                reason = 'The Prius footprint extends outside the drivable corridor.'
            else:
                reason = 'The candidate bypasses a prescribed section.'
            problem = TrajectoryError(f'{section_at((x, y))} ({x:.1f}, {y:.1f}) · {reason}', (x, y))
    raise problem
