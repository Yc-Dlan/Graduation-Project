"""Convert a directed island route into a validated low-speed Prius trajectory."""

import argparse
from itertools import product
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from shapely import get_parts
from shapely.geometry import LineString, Point, mapping, shape
from shapely.ops import unary_union

from .island_geometry import lane_gate
from .island_map import FRAME, stream_key
from .island_route import load_planner
from .prius_trajectory import RouteCorridor, TrajectoryError, speed_profile, tangent_connector


class LaneAxis:
    def __init__(self, features, lane):
        props, self.surface = features[lane['id']]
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


def waypoints(axes, reach, start_area, goal_area, offset):
    points = []
    if start_area:
        points.append(axes[0].terminal(True, offset))
    for i, axis in enumerate(axes):
        s, e = axis.start, axis.end
        midpoint = (s + e) / 2
        trim = min(reach, (e - s)*.48)
        if i == 0:
            first = s if start_area else midpoint
        else:
            first = s + trim
        if i == len(axes) - 1:
            last = e if goal_area else midpoint
        else:
            last = e - trim
        count = max(1, math.ceil((last - first)/9))
        stations = np.linspace(first, last, count + 1) if last - first > .18 else [midpoint]
        for index, station in enumerate(stations):
            if i == 0 and start_area and index == 0:
                continue
            if i == len(axes) - 1 and goal_area and index == len(stations) - 1:
                continue
            points.append(axis.waypoint(station))
    if goal_area:
        points.append(axes[-1].terminal(False, offset))
    return points


def connect_waypoints(points, regions, corridor):
    if len(points) < 2:
        raise ValueError('Select distinct start and goal positions.')
    if not corridor.regions[0].covers(Point(points[0][:2])):
        raise TrajectoryError(f'{regions[0]}: start is outside the route area.', points[0][:2])
    if not corridor.regions[-1].covers(Point(points[-1][:2])):
        raise TrajectoryError(f'{regions[-1]}: goal is outside the route area.', points[-1][:2])
    handles = ((1/3, 1/3), *product((.2, .28, .36, .44, .52, .60, .68), repeat=2))
    progress, sections = 0, []
    for a, b in zip(points, points[1:]):
        for handle in handles:
            curve = tangent_connector(a[:2], b[:2], a[2], b[2], handles=handle)
            if curve is None:
                continue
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


def build_island_trajectory(data, planner, route):
    validate_route(planner, route)
    features = {f['id']: (f['properties'], shape(f['geometry'])) for f in data['features']}
    axes = [LaneAxis(features, lane) for lane in route['lanes']]
    start_area, goal_area = (route[key] in planner.areas for key in ('start', 'goal'))
    regions, corridor = make_corridor(features, route, axes, start_area, goal_area)
    offsets = (6, 4, 3) if start_area or goal_area else (6,)
    for offset, reach in product(offsets, (6, 8, 10, 4, 5, 7, 9, 12, 15, 18)):
        try:
            points = waypoints(axes, reach, start_area, goal_area, offset)
            poses = connect_waypoints(points, regions, corridor)
        except TrajectoryError as error:
            last_error = error
            continue
        rows = speed_profile(poses)
        if rows[-1][0] < 2:
            raise ValueError('Select endpoints at least 2 m apart for the Prius.')
        return dict(route, vehicle='prius', trajectory=rows,
                    points=[row[1:3] for row in rows],
                    spawn={'x': rows[0][1], 'y': rows[0][2], 'z': .08, 'yaw_rad': rows[0][3]})
    raise last_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path, help='Global route JSON exported by the planner')
    parser.add_argument('--output', required=True, type=Path, help='Prius trajectory for Gazebo')
    parser.add_argument('--map', type=Path, help='Path to partitions.geojson')
    parser.add_argument('--reviews', type=Path, help='Path to turn-reviews.json')
    args = parser.parse_args()
    try:
        data, planner = load_planner(args.map, args.reviews)
        route = json.loads(args.route.read_text(encoding='utf-8'))
        result = build_island_trajectory(data, planner, route)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n',
                               encoding='utf-8')
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    print(f"{result['trajectory'][-1][0]:.1f} m validated trajectory → {args.output}")


if __name__ == '__main__':
    main()
