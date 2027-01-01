"""Convert a directed island route into a validated low-speed Prius trajectory."""

import argparse
from dataclasses import asdict
from itertools import product
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from shapely import get_parts
from shapely.geometry import LineString, Point, mapping, shape
from shapely.ops import unary_union

from .island_cubic_fillet import fillet_windows
from .island_centerline_anchors import plan_centerline
from .island_geometry import lane_gate
from .island_map import FRAME, stream_key
from .island_route import load_planner
from .prius_quintic_hermite import quintic_candidates
from .prius_trajectory import RouteCorridor, TrajectoryError, speed_profile, tangent_connector


TRAJECTORY_METHODS = ('cubic_fixed', 'cubic_fillet', 'quintic_fillet', 'quintic_centerline')


class LaneAxis:
    def __init__(self, features, lane):
        self.lane_id = lane['id']
        props, self.surface = features[self.lane_id]
        section = props['parent'] if props['kind'] == 'lane' else lane['id']
        props = features[section][0]
        sign = lane['axis_direction']
        self.axis = LineString(props['reference_axis_xy_m'][::sign])
        self.ends = props['endpoints'][::sign]
        self.contacts = [lane_gate(features, end['area'], role, lane)
                         for end, role in zip(self.ends, ('outgoing', 'incoming'))]
        self.start, self.end = (self.axis.project(Point(point)) for point in self.contacts)

    def heading(self, station):
        a = self.axis.interpolate(max(0, station - .6))
        b = self.axis.interpolate(min(self.axis.length, station + .6))
        return math.atan2(b.y - a.y, b.x - a.x)

    def waypoint(self, station):
        point = self.axis.interpolate(station)
        heading = self.heading(station)
        dx, dy = -math.sin(heading), math.cos(heading)
        cross = LineString([(point.x + m*dx, point.y + m*dy) for m in (-16, 16)])
        pieces = (g for g in get_parts(self.surface.intersection(cross)) if g.length > .02)
        cut = min(pieces, key=point.distance, default=None)
        if cut is None:
            raise TrajectoryError('Cannot find the lane center at this station.', point.coords[0])
        center = cut.interpolate(.5, normalized=True)
        return center.x, center.y, heading

    def terminal(self, incoming, offset):
        index = 0 if incoming else 1
        distance = -offset if incoming else offset
        station = self.start + .15 if incoming else self.end - .15
        yaw = self.heading(station)
        x, y = self.contacts[index]
        return x + distance*math.cos(yaw), y + distance*math.sin(yaw), yaw

    def curvature(self, station):
        before = max(self.start+.04, station - 1.5)
        after = min(self.end-.04, station + 1.5)
        if after-before < .1:
            return 0.0
        a = self.waypoint(before)
        b = self.waypoint(after)
        distance = math.dist(a[:2], b[:2])
        return math.remainder(b[2]-a[2], math.tau) / distance if distance > .05 else 0.0


def validate_route(planner, route):
    if route.get('frame_id') != FRAME:
        raise ValueError('Expected an island_v06 route.')
    lanes, actions = route['lanes'], route['actions']
    if not lanes:
        raise ValueError('The route needs at least one directed lane and distinct endpoints.')
    streams = [stream_key(lane) for lane in lanes]
    if len(actions) != len(lanes) - 1 or any(lane not in planner.lengths for lane in streams):
        raise ValueError('The route has inconsistent lane directions or actions.')
    starts = planner.endpoint(route['start'], 'outgoing')
    goals = planner.endpoint(route['goal'], 'incoming')
    if streams[0] not in starts or streams[-1] not in goals:
        raise ValueError('The lanes do not match the start and goal.')
    for entry, exit_lane, move in zip(streams, streams[1:], actions):
        active = any(
            target == exit_lane and current['junction'] == move['junction']
            for target, current in planner.transitions.get(entry, ())
        )
        if not active or (stream_key(move['incoming']), stream_key(move['outgoing'])) != (entry, exit_lane):
            raise ValueError(f"{move['junction']}: this transition is not permitted by the current map and reviews.")


def make_corridor(features, route, axes, start_area, goal_area):
    lanes = route['lanes']
    regions = [lanes[0]['id']]
    gates = []
    if start_area:
        regions.insert(0, route['start'])
        gates.append(axes[0].ends[0]['gate'])
    for move, lane, left, right in zip(route['actions'], lanes[1:], axes, axes[1:]):
        regions.extend((move['junction'], lane['id']))
        gates.extend((left.ends[1]['gate'], right.ends[0]['gate']))
    if goal_area:
        regions.append(route['goal'])
        gates.append(axes[-1].ends[1]['gate'])
    polygons = {key: features[key][1] for key in regions}
    sections = {key: {'connections': []} for key in regions}
    for entry, exit_id, gate in zip(regions, regions[1:], gates):
        sections[entry]['connections'].append({
            'section_id': exit_id, 'boundary': mapping(features[gate][1]),
        })
    road = unary_union(list(polygons.values())).buffer(.025).buffer(-.025)
    router = SimpleNamespace(regions=polygons, sections=sections)
    return regions, RouteCorridor(router, regions, road)


def waypoints(axes, reach, start_area, goal_area, offset, *, trims=None, with_curvature=False):
    points = []
    overlaps = []
    if start_area:
        point = axes[0].terminal(True, offset)
        points.append((*point, 0.) if with_curvature else point)
    for i, axis in enumerate(axes):
        s, e = axis.start, axis.end
        midpoint = (s + e) / 2
        if trims is None:
            lead_in = lead_out = min(reach, (e - s)*.48)
        else:
            lead_in, lead_out = trims[i]
        if i == 0:
            first = s if start_area else midpoint
        else:
            first = s + lead_in
        if i == len(axes) - 1:
            last = e if goal_area else midpoint
        else:
            last = e - lead_out
        if trims is not None and last < first:
            overlaps.append((axis, first - last))
            continue
        count = max(1, math.ceil((last - first)/9))
        if trims is not None and 0 < last-first < .05:
            raise TrajectoryError(f"{axis.ends[1]['area']}: circular turn anchors are too close.",
                                  axis.contacts[1])
        if last-first > (.05 if trims is not None else .18):
            stations = np.linspace(first, last, count + 1)
        elif trims is not None:
            stations = [first]
        else:
            stations = [midpoint]
        for index, station in enumerate(stations):
            if i == 0 and start_area and index == 0:
                continue
            if i == len(axes) - 1 and goal_area and index == len(stations) - 1:
                continue
            point = axis.waypoint(station)
            points.append((*point, axis.curvature(station)) if with_curvature else point)
    if overlaps:
        details = ', '.join(
            f"{axis.lane_id} ({axis.ends[0]['area']} → {axis.ends[1]['area']}, {overlap:.2f} m)"
            for axis, overlap in overlaps
        )
        raise TrajectoryError(f'Turn anchors overlap or extend beyond the selected endpoint: {details}.',
                              overlaps[0][0].contacts[1])
    if goal_area:
        point = axes[-1].terminal(False, offset)
        points.append((*point, 0.) if with_curvature else point)
    return points


def cubic_candidates(start, goal):
    handles = ((1/3, 1/3), *product((.2, .28, .36, .44, .52, .60, .68), repeat=2))
    for handle in handles:
        curve = tangent_connector(start[:2], goal[:2], start[2], goal[2], handles=handle)
        if curve is not None:
            yield curve


def connect_waypoints(points, regions, corridor, *, candidates=cubic_candidates):
    if len(points) < 2:
        raise ValueError('Select distinct start and goal positions.')
    if not corridor.regions[0].covers(Point(points[0][:2])):
        raise TrajectoryError(f'{regions[0]}: start is outside the route area.', points[0][:2])
    if not corridor.regions[-1].covers(Point(points[-1][:2])):
        raise TrajectoryError(f'{regions[-1]}: goal is outside the route area.', points[-1][:2])
    progress, sections = 0, []
    for a, b in zip(points, points[1:]):
        for curve in candidates(a, b):
            reached, bad = corridor.motion(curve[:, :3], progress)
            if bad is None:
                sections.append(curve if not sections else curve[1:])
                progress = reached
                break
        else:
            raise TrajectoryError(
                f'{regions[progress]}: no forward connection found to the next waypoint '
                'within the route corridor and Prius steering limit.', b[:2],
            )
    if progress != len(regions) - 1:
        raise TrajectoryError(f'{regions[progress]}: the path did not reach {regions[-1]}.', points[-1][:2])
    return np.concatenate(sections)


def format_trajectory(route, poses, method):
    rows = speed_profile(poses)
    if rows[-1][0] < 2:
        raise ValueError('Select endpoints at least 2 m apart for the Prius.')
    result = dict(route, vehicle='prius', trajectory=rows, trajectory_method=method,
                  points=[row[1:3] for row in rows],
                  spawn={'x': rows[0][1], 'y': rows[0][2], 'z': .08, 'yaw_rad': rows[0][3]})
    result.pop('turn_guides', None)
    result.pop('trajectory_anchors', None)
    return result


def build_island_trajectory(data, planner, route, *, method='cubic_fixed'):
    if method not in TRAJECTORY_METHODS:
        raise ValueError(f'Unknown trajectory method: {method}')
    validate_route(planner, route)
    features = {f['id']: (f['properties'], shape(f['geometry'])) for f in data['features']}
    axes = [LaneAxis(features, lane) for lane in route['lanes']]
    start_area, goal_area = (route[key] in planner.areas for key in ('start', 'goal'))
    regions, corridor = make_corridor(features, route, axes, start_area, goal_area)
    if method == 'quintic_centerline':
        poses, anchors = plan_centerline(axes, regions, corridor, start_area, goal_area)
        return dict(format_trajectory(route, poses, method), trajectory_anchors=anchors)
    offsets = (6, 4, 3) if start_area or goal_area else (6,)
    use_quintic = method == 'quintic_fillet'
    candidates = quintic_candidates if use_quintic else cubic_candidates
    parameters = ((6, 8, 10, 4, 5, 7, 9, 12, 15, 18) if method == 'cubic_fixed'
                  else (0, .5, 1, 1.5, 2, 3, 4))
    first_anchor_error = first_connection_error = None
    for offset, parameter in product(offsets, parameters):
        try:
            trims, guides = (fillet_windows(axes, route['actions'], parameter)
                             if method != 'cubic_fixed' else (None, {}))
            points = waypoints(axes, parameter, start_area, goal_area, offset, trims=trims,
                               with_curvature=use_quintic)
        except TrajectoryError as error:
            if first_anchor_error is None:
                first_anchor_error = error
            continue
        try:
            poses = connect_waypoints(points, regions, corridor, candidates=candidates)
        except TrajectoryError as error:
            if first_connection_error is None:
                first_connection_error = error
            continue
        result = format_trajectory(route, poses, method)
        if guides:
            result['turn_guides'] = [
                dict(asdict(guide), junction=route['actions'][i]['junction'],
                     turn_start_xy_m=axes[i].waypoint(axes[i].end-guide.entry_trim_m)[:2],
                     recovery_xy_m=axes[i+1].waypoint(axes[i+1].start+guide.exit_trim_m)[:2])
                for i, guide in guides.items()
            ]
        return result
    raise first_connection_error or first_anchor_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path, help='Global route JSON exported by the planner')
    parser.add_argument('--output', required=True, type=Path, help='Prius trajectory for Gazebo')
    parser.add_argument('--method', choices=TRAJECTORY_METHODS, default='cubic_fixed')
    parser.add_argument('--map', type=Path, help='Path to partitions.geojson')
    parser.add_argument('--reviews', type=Path, help='Path to turn-reviews.json')
    args = parser.parse_args()
    try:
        data, planner = load_planner(args.map, args.reviews)
        route = json.loads(args.route.read_text(encoding='utf-8'))
        result = build_island_trajectory(data, planner, route, method=args.method)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n',
                               encoding='utf-8')
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    print(f"{result['trajectory'][-1][0]:.1f} m validated {args.method} trajectory → {args.output}")


if __name__ == '__main__':
    main()
