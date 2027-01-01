"""Shared Prius geometry, curve validation and nominal trajectory speeds."""

import math

import numpy as np
from shapely.geometry import LineString, MultiPoint, Point, Polygon, shape
from shapely.ops import unary_union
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


def tangent_connector(start, goal, start_yaw, goal_yaw, *, handles=(1/3, 1/3)):
    """Sample a cubic with specified endpoint headings and analytical curvature."""
    length = math.dist(start, goal)
    if length < .05:
        return None
    a, d = np.asarray(start), np.asarray(goal)
    b = a + length * handles[0] * np.array([math.cos(start_yaw), math.sin(start_yaw)])
    c = d - length * handles[1] * np.array([math.cos(goal_yaw), math.sin(goal_yaw)])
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


def speed_profile(samples):
    xy, yaw, curvature = samples[:, :2], np.unwrap(samples[:, 2]), samples[:, 3]
    arclength = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    speed = np.minimum(1.0, np.sqrt(.10 / np.maximum(np.abs(curvature), 1e-5)))
    speed = np.minimum(speed, np.sqrt(2 * .38 * (arclength[-1] - arclength)))
    for i in range(len(speed) - 2, -1, -1):
        speed[i] = min(speed[i], math.sqrt(speed[i+1]**2 + .76 * (arclength[i+1] - arclength[i])))
    return np.column_stack((arclength, xy, yaw, curvature, speed)).tolist()
