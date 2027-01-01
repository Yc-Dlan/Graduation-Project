"""Select shared lane-center anchors for a forward quintic trajectory."""

from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np
from shapely.geometry import Point

from .prius_lateral_tracking import REAR_OFFSET_M, body_headings
from .prius_quintic_hermite import quintic_candidates
from .prius_trajectory import MAX_CURVATURE, TrajectoryError, clearance_polygon


@dataclass
class Link:
    cost: float
    pose: tuple
    body_yaw: float
    curve: np.ndarray | None = None
    parent: 'Link | None' = None


def lane_bands(axis, fixed_start, fixed_goal, refine):
    """Place a single shared anchor on a short lane, and bands on longer lanes."""
    s, e = axis.start, axis.end
    mid = (s+e)/2
    if fixed_start and fixed_goal:
        return [(mid,)]
    lo, hi = (mid if fixed_start else s + .20), (mid if fixed_goal else e - .20)
    if lo >= hi:
        return [(mid,)]
    length = hi-lo
    if length <= 12:
        if fixed_start or fixed_goal:
            return [(mid,)]
        stations = set(np.linspace(lo, hi, 7))
        # Refine near the gate where a few decimeters can decide body clearance.
        if refine:
            stations.update(s+d for d in (.55, 2., 4., 4.2) if lo < s+d < hi)
            stations.update(e-d for d in (.55, 2.) if lo < e-d < hi)
        return [sorted(stations)]
    reach = min(9., length*.32)
    entrance = list(np.linspace(lo, lo+reach, 6))
    exit_points = list(np.linspace(hi-reach, hi, 6))
    if refine:
        entrance.append(min(lo+reach, s+.55))
        exit_points.append(max(hi-reach, e-.55))
    bands = [(lo,) if fixed_start else entrance]
    middle = max(0, math.ceil((length - 2*reach)/10) - 1)
    bands.extend((x,) for x in np.linspace(lo+reach, hi-reach, middle+2)[1:-1])
    bands.append((hi,) if fixed_goal else exit_points)
    return bands


def anchor_groups(axes, start_area, goal_area, flexible_heading, refine):
    if start_area:
        yield 0, [((*axes[0].terminal(True, offset), 0.), 2*(6.-offset))
                  for offset in (6., 4., 3., 2., 1.)]
    for i, axis in enumerate(axes):
        index = 2*i + int(start_area)
        fixed_start = i == 0 and not start_area
        fixed_goal = i == len(axes)-1 and not goal_area
        bands = lane_bands(axis, fixed_start, fixed_goal, refine)
        for k, stations in enumerate(bands):
            fixed = (k == 0 and fixed_start) or (k == len(bands)-1 and fixed_goal)
            near_gate = k in (0, len(bands)-1)
            headings = ((0., -.12, .12, -.24, .24, -.34, .34)
                        if flexible_heading and near_gate and not fixed else (0.,))
            poses = []
            for station in stations:
                x, y, yaw = axis.waypoint(station)
                curvature = axis.curvature(station)
                poses.extend(((x, y, yaw+d, curvature), 2*abs(d)) for d in headings)
            yield index, poses
    if goal_area:
        yield 2*len(axes) - 1 + int(start_area), [
            ((*axes[-1].terminal(False, offset), 0.), 2*(6.-offset)) for offset in (6., 4., 3., 2., 1., .4)
        ]


def best_link(sources, target, penalty, first, last, connect):
    # Try the cheapest prefixes first. Straight-line distance bounds any curve.
    ordered = sorted(sources, key=lambda node: node.cost + math.dist(node.pose[:2], target[:2]))
    for node in ordered:
        candidate = connect(first, last, node.pose, target, node.body_yaw)
        if candidate is not None:
            curve, length, yaw = candidate
            return Link(node.cost + length + penalty, target, yaw, curve, node)
    return None


def plan_centerline(axes, regions, corridor, start_area, goal_area):
    if len(axes) == 1 and not start_area and not goal_area:
        raise ValueError('Select distinct start and goal positions.')

    @lru_cache(maxsize=16000)
    def connect(first, last, start, target, initial_yaw):
        for curve in quintic_candidates(start, target):
            xy = curve[:, :2]
            stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
            yaw = body_headings(stations, curve[:, 2], initial_yaw)
            rear_curvature = np.tan(curve[:, 2]-yaw)/REAR_OFFSET_M
            if np.max(abs(rear_curvature)) > MAX_CURVATURE:
                continue
            body = np.column_stack((xy, yaw))
            if not all(corridor.covers(clearance_polygon(*pose)) for pose in body[1:-1:8]):
                continue
            if corridor.motion(body, first) == (last, None):
                return curve, stations[-1], yaw[-1]
        return None

    for flexible_heading, refine in ((False, True), (True, False), (True, True)):
        links = []
        first = None
        for last, options in anchor_groups(axes, start_area, goal_area, flexible_heading, refine):
            eligible = [(pose, penalty) for pose, penalty in options
                        if corridor.regions[last].covers(Point(pose[:2]))
                        and corridor.covers(clearance_polygon(*pose[:3]))]
            if first is None:
                links = [Link(penalty, pose, pose[2]) for pose, penalty in eligible]
            else:
                links = [link for pose, penalty in eligible if
                         (link := best_link(links, pose, penalty, first, last, connect)) is not None]
            if not links:
                label = f'{regions[first]} → {regions[last]}' if first is not None else regions[last]
                point = options[0][0][:2]
                break
            first = last
        else:
            node = min(links, key=lambda link: link.cost)
            curves = []
            anchors = [node.pose]
            while node.parent is not None:
                curves.append(node.curve[1:])
                node = node.parent
                anchors.append(node.pose)
            return np.vstack((node.pose, *reversed(curves))), list(reversed(anchors))
    raise TrajectoryError(f'{label}: no validated connection among the sampled lane-center anchors.', point)
