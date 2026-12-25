"""Build and validate a low-speed trajectory for the Baylands Prius."""

import math
from heapq import heappop, heappush
from itertools import count
from time import monotonic

import numpy as np
from shapely.geometry import LineString, MultiPoint, Point, Polygon, shape
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep


WHEELBASE = 2.86
STEERING_LIMIT = 0.5
# Limit centerline curvature by the inner steering knuckle (1.52 m kingpin track).
MAX_CURVATURE = 1 / (WHEELBASE / math.tan(STEERING_LIMIT) + 1.52 / 2)
SAMPLE_SPACING = 0.18
BODY = np.array([[2.38, .98], [2.38, -.98], [-2.34, -.98], [-2.34, .98]])
BODY_RADIUS = float(np.linalg.norm(BODY, axis=1).max())
TRACKING_CURVATURE = .88 * MAX_CURVATURE


class TrajectoryError(ValueError):
    def __init__(self, message, point, suggestion=None):
        super().__init__(message)
        self.point = tuple(point)
        self.suggestion = suggestion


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


class RouteCorridor:
    """Check motion against the ordered sections, gates and swept footprint."""

    def __init__(self, router, sections, road):
        self.covers = prep(road.buffer(.002)).covers
        self.regions = [prep(router.regions[key].buffer(.025)) for key in sections]
        self.gates = []
        for entry, exit_id in zip(sections, sections[1:]):
            boundaries = [
                shape(link['boundary'])
                for source, target in ((entry, exit_id), (exit_id, entry))
                for link in router.sections[source].get('connections', [])
                if link['section_id'] == target
            ]
            self.gates.append(unary_union(boundaries))

    def advance(self, index, origin, target):
        point = Point(target)
        if self.regions[index].covers(point):
            return index
        if (index + 1 < len(self.regions) and self.regions[index + 1].covers(point)
                and self.gates[index].distance(LineString([origin, target])) <= .055):
            return index + 1
        return None

    def motion(self, poses, index=0):
        """Return the last section reached and the index of an invalid sample."""
        footprint = clearance_polygon(*poses[0])
        if not self.covers(footprint):
            return index, 0
        for i, (origin, target) in enumerate(zip(poses, poses[1:]), 1):
            next_index = self.advance(index, origin[:2], target[:2])
            if next_index is None:
                return index, i
            following = clearance_polygon(*target)
            swept = MultiPoint(list(footprint.exterior.coords) + list(following.exterior.coords)).convex_hull
            turn = abs(math.remainder(target[2] - origin[2], math.tau))
            if turn > 1e-5:
                # Bound the rotational sagitta between the endpoint footprints.
                swept = swept.buffer(BODY_RADIUS * (1 - math.cos(turn / 2)))
            if not self.covers(swept):
                return index, i
            footprint = following
            index = next_index
        return index, None


def tangent_connector(start, goal, start_yaw, goal_yaw):
    """Sample a cubic with specified endpoint headings and analytical curvature."""
    length = math.dist(start, goal)
    if length < .05:
        return None
    a, d = np.asarray(start), np.asarray(goal)
    b = a + length / 3 * np.array([math.cos(start_yaw), math.sin(start_yaw)])
    c = d - length / 3 * np.array([math.cos(goal_yaw), math.sin(goal_yaw)])
    t = np.linspace(0, 1, max(4, math.ceil(1.5 * length / SAMPLE_SPACING)))[:, None]
    u = 1 - t
    xy = u**3 * a + 3 * u*u*t * b + 3 * u*t*t * c + t**3 * d
    tangent = 3 * (u*u*(b-a) + 2*u*t*(c-b) + t*t*(d-c))
    norm = np.linalg.norm(tangent, axis=1)
    if np.min(norm) < .01:
        return None
    second = 6 * (u*(c-2*b+a) + t*(d-2*c+b))
    curvature = (tangent[:, 0] * second[:, 1] - tangent[:, 1] * second[:, 0]) / norm**3
    if np.max(np.abs(curvature)) > TRACKING_CURVATURE:
        return None
    yaw = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    return np.column_stack((xy, yaw, curvature))


def endpoint_headings(corridor, point, direction, section, name, reachable=None):
    angles = [direction + math.radians(offset) for offset in (0, -15, 15, -30, 30, -60, 60, -90, 90)]
    available = [yaw for yaw in angles if corridor.covers(clearance_polygon(*point, yaw))]
    if available:
        return available
    deadline = monotonic() + 1.5
    for distance in (.4, .8, 1.2, 1.8, 2.5):
        for angle in np.arange(0, math.tau, math.pi / 8):
            if monotonic() >= deadline:
                break
            candidate = point + distance * np.array([math.cos(angle), math.sin(angle)])
            if not corridor.regions[section].covers(Point(candidate)):
                continue
            headings = [yaw for yaw in angles if corridor.covers(clearance_polygon(*candidate, yaw))]
            if headings and (reachable is None or reachable(candidate, headings)):
                raise TrajectoryError(
                    f'{name} cannot fit the Prius. Suggested point: ({candidate[0]:.1f}, {candidate[1]:.1f}). '
                    'Select it on the map to confirm.', point, tuple(candidate),
                )
    raise TrajectoryError(f'{name} cannot fit the Prius. Select a point farther from the curb.', point)


def finish_connector(corridor, pose, goal, section, goal_angles, previous_curvature=None):
    """Find a validated tangent connection from this pose to the exact goal."""
    final = len(corridor.regions) - 1
    for yaw in sorted(goal_angles, key=lambda angle: abs(math.remainder(angle - pose[2], math.tau))):
        curve = tangent_connector(pose[:2], goal, pose[2], yaw)
        if (curve is not None and previous_curvature is not None
                and abs(curve[0, 3] - previous_curvature) > .04):
            continue
        if curve is None:
            continue
        line = LineString(curve[:, :2])
        if any(gate.distance(line) > .055 for gate in corridor.gates[section:]):
            continue
        if corridor.motion(curve[:, :3], section) == (final, None):
            return curve
    return None


def search_local_poses(corridor, start, goal, start_angles, goal_angles):
    """Search forward arcs in x, y, heading and ordered corridor section."""
    final = len(corridor.regions) - 1

    for yaw in start_angles:
        curve = finish_connector(corridor, (*start, yaw), goal, 0, goal_angles)
        if curve is not None:
            return curve

    queue, sequence, distances = [], count(), {}
    search_limit = 1200
    deadline = monotonic() + 2.5

    def enqueue(pose, section, curvature, cost, edge, parent):
        x, y, yaw = pose
        key = (round(x / .65), round(y / .65), round(math.remainder(yaw, math.tau) / .16),
               section, curvature)
        if cost >= distances.get(key, math.inf):
            return
        distances[key] = cost
        heappush(queue, (cost + 1.10 * math.dist(pose[:2], goal), next(sequence),
                         cost, key, pose, section, curvature, (edge, parent)))

    for yaw in start_angles:
        enqueue((*start, yaw), 0, 0., 0., None, None)
    for _ in range(search_limit):
        if not queue or monotonic() >= deadline:
            break
        _, _, cost, key, pose, section, previous_curvature, trace = heappop(queue)
        if cost != distances[key]:
            continue
        distance = math.dist(pose[:2], goal)
        if .05 < distance < 9:
            curve = finish_connector(corridor, pose, goal, section, goal_angles, previous_curvature)
            if curve is not None:
                edges = [curve]
                edge, parent = trace
                while edge is not None:
                    edges.append(edge[:-1])
                    edge, parent = parent
                return np.concatenate(edges[::-1])
        if distance <= .05 and section == final:
            continue
        x, y, yaw = pose
        travel = np.linspace(0., 1.45, 10)
        ds = travel[1] - travel[0]
        for curvature in (0., -.055, .055, -.105, .105, -TRACKING_CURVATURE, TRACKING_CURVATURE):
            curvatures = previous_curvature + (curvature - previous_curvature) * np.minimum(travel / .6, 1.)
            increments = (curvatures[:-1] + curvatures[1:]) * ds / 2
            angle = yaw + np.r_[0., np.cumsum(increments)]
            midpoint = (angle[:-1] + angle[1:]) / 2
            xs = x + np.r_[0., np.cumsum(ds * np.cos(midpoint))]
            ys = y + np.r_[0., np.cumsum(ds * np.sin(midpoint))]
            poses = np.column_stack((xs, ys, angle))
            reached, bad = corridor.motion(poses, section)
            if bad is None:
                edge = np.column_stack((poses, curvatures))
                enqueue(tuple(poses[-1]), reached, curvature, cost + 1.45 * (1 + abs(curvature)), edge, trace)
    return None


def speed_profile(samples):
    xy, yaw, curvature = samples[:, :2], np.unwrap(samples[:, 2]), samples[:, 3]
    arclength = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    speed = np.minimum(1.0, np.sqrt(.10 / np.maximum(np.abs(curvature), 1e-5)))
    speed = np.minimum(speed, np.sqrt(2 * .38 * (arclength[-1] - arclength)))
    for i in range(len(speed) - 2, -1, -1):
        speed[i] = min(speed[i], math.sqrt(speed[i+1]**2 + .76 * (arclength[i+1] - arclength[i])))
    return np.column_stack((arclength, xy, yaw, curvature, speed)).tolist()


def build_trajectory(router, route):
    route_sections = [step.section for step in route.steps if step.action != 'STOP']
    # Close centimetre-scale digitization seams. Do not enlarge the exterior road edge.
    road = unary_union([router.regions[key] for key in route_sections]).buffer(.025).buffer(-.025)
    corridor = RouteCorridor(router, route_sections, road)
    vertices = [np.array(route.points[0])]
    for point in route.points[1:-1]:
        if np.linalg.norm(point - vertices[-1]) >= .35 and math.dist(point, route.points[-1]) >= .35:
            vertices.append(np.array(point))
    if math.dist(vertices[0], route.points[-1]) < 2:
        raise ValueError(f'{route_sections[0]}: select endpoints at least 2 m apart for autonomous driving.')
    vertices.append(np.array(route.points[-1]))

    if route_sections in (['L092', 'J054', 'J002', 'L002'], ['L002', 'J002', 'J054', 'L092']):
        start, goal = vertices[0], vertices[-1]
        direction = math.atan2(goal[1] - start[1], goal[0] - start[0])
        start_angles = endpoint_headings(corridor, start, direction, 0, 'Start')

        def reachable(candidate, headings):
            return any(finish_connector(corridor, (*start, yaw), candidate, 0, headings) is not None
                       for yaw in start_angles[:3])

        goal_angles = endpoint_headings(corridor, goal, direction, len(route_sections) - 1, 'Goal', reachable)
        samples = search_local_poses(corridor, start, goal, start_angles, goal_angles)
        if samples is None:
            raise TrajectoryError('No validated forward trajectory through J054 and J002 for these points.', goal)
        return speed_profile(samples)

    def section_at(point):
        xy = Point(point)
        return min(route_sections, key=lambda key: router.regions[key].distance(xy))

    problem = TrajectoryError(f'{route_sections[0]}: no drivable corridor.', vertices[0])
    best_score = math.inf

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
        peak = int(np.argmax(np.abs(curvature)))
        steering = abs(curvature[peak]) / TRACKING_CURVATURE
        progress, bad = corridor.motion(np.column_stack((xy, yaw)))
        if bad is None and progress == len(route_sections) - 1 and steering <= 1:
            return speed_profile(np.column_stack((xy, yaw, curvature)))
        score = max(1., steering) + (1 - bad / len(xy) if bad is not None else 0.)
        if score < best_score:
            best_score = score
            index = peak if steering > 1 else bad if bad is not None else -1
            x, y = xy[index]
            if steering > 1:
                reason = (f'Turn radius {1 / abs(curvature[peak]):.1f} m; '
                          f'at least {1 / TRACKING_CURVATURE:.1f} m is required for tracking.')
            elif bad is not None:
                reason = 'The swept vehicle footprint or the required section crossing is outside the corridor.'
            else:
                reason = 'The candidate bypasses a prescribed section.'
            problem = TrajectoryError(f'{section_at((x, y))} ({x:.1f}, {y:.1f}) · {reason}', (x, y))
    raise problem
