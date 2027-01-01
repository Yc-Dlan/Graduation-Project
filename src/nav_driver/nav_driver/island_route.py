"""Find the shortest directed route through the Island V0.6 road network."""

import argparse
from collections import defaultdict
from functools import cached_property
import json
from math import dist
from pathlib import Path

from .island_map import FRAME, movement_id, read_reviews, stream_key
from .route_astar import astar
from .route_search import dijkstra


def section_metrics(axis):
    legs = [dist(a, b) for a, b in zip(axis, axis[1:])]
    length = sum(legs)
    remaining = length / 2
    for start, end, leg in zip(axis, axis[1:], legs):
        if leg and remaining <= leg:
            fraction = remaining / leg
            return length, tuple(a + (b - a) * fraction for a, b in zip(start, end))
        remaining -= leg
    return length, tuple(axis[-1])


class IslandRoutePlanner:
    """Search between lane midpoints or the gates of a junction or parking area."""

    def __init__(self, data, decisions):
        if data.get('frame_id') != FRAME:
            raise ValueError('Expected an island_v06 map')
        features = {f['id']: f['properties'] for f in data['features']}
        sections = {}
        self.lengths = {}
        self.midpoints = {}
        self.lane_rules = {}
        self.areas = {}
        self.transitions = defaultdict(list)
        self.blocked_transitions = defaultdict(list)
        movements = set()
        for ident, props in features.items():
            if props['kind'] in {'main_road_section', 'side_road_section'}:
                sections[ident] = section_metrics(props['reference_axis_xy_m'])
        for ident, props in features.items():
            section = props['parent'] if props['kind'] == 'lane' else ident
            directions = props.get('allowed_axis_directions', [])
            if directions:
                section_props = features[section]
                self.lane_rules[ident] = {
                    'road': section_props['parent'],
                    'section': section,
                    'allowed_axis_directions': directions,
                    'travel_direction': props.get('travel_direction'),
                    'reference_axis_from_to': [end['area'] for end in section_props['endpoints']],
                }
            for direction in directions:
                self.lengths[ident, direction], self.midpoints[ident, direction] = sections[section]
            if props['kind'] in {'junction', 'parking'}:
                self.areas[ident] = props['approaches']
            for candidate in props.get('movement_candidates', []):
                key = movement_id(ident, candidate)
                movements.add(key)
                decision = decisions.get(key, {})
                status = decision.get('status', candidate['status'])
                entry = stream_key(candidate['incoming'])
                exit_lane = stream_key(candidate['outgoing'])
                action = decision.get('action', candidate['maneuver_hint'])
                if status in {'allowed', 'auto_selected'}:
                    self.transitions[entry].append((exit_lane, {
                        'junction': ident,
                        'incoming': candidate['incoming'],
                        'outgoing': candidate['outgoing'],
                        'action': action,
                        'heading_change_deg': candidate['heading_change_deg'],
                        'status': status,
                        'note': decision.get('note', ''),
                    }))
                else:
                    self.blocked_transitions[entry].append((exit_lane, ident, action, status))
        stale = decisions.keys() - movements
        if stale:
            raise ValueError('Review records do not match the map: ' + ', '.join(sorted(stale)))

    def endpoint(self, ident, role):
        if ident in self.areas:
            return {
                stream_key(stream): self.lengths[stream_key(stream)] / 2
                for approach in self.areas[ident] for stream in approach[role]
            }
        lane, sep, direction = ident.rpartition(':')
        if sep and direction in {'+1', '-1'}:
            key = lane, int(direction)
            if key not in self.lengths:
                raise ValueError(f'Unknown lane or disallowed direction: {ident}')
            return {key: 0.0}
        options = {key: 0.0 for key in self.lengths if key[0] == ident}
        if not options:
            raise ValueError(f'Unknown lane, yellow-road section or area: {ident}')
        if len(options) > 1:
            raise ValueError(f'Specify travel direction with {ident}:+1 or {ident}:-1')
        return options

    def edge_cost(self, entry, exit_lane):
        return (self.lengths[entry] + self.lengths[exit_lane]) / 2

    @cached_property
    def heuristic_scale(self):
        # Junction interiors have zero cost in this model. Cap the geometric
        # estimate so its change across each edge fits inside the actual cost.
        scale = 1.0
        for entry, edges in self.transitions.items():
            for exit_lane, _ in edges:
                separation = dist(self.midpoints[entry], self.midpoints[exit_lane])
                if separation:
                    scale = min(scale, self.edge_cost(entry, exit_lane) / separation)
        return scale

    def plan(self, start, goal, *, algorithm='dijkstra'):
        if algorithm not in {'dijkstra', 'astar'}:
            raise ValueError(f'Unknown route search algorithm: {algorithm}')
        starts = self.endpoint(start, 'outgoing')
        goals = self.endpoint(goal, 'incoming')
        result = {'frame_id': FRAME, 'start': start, 'goal': goal,
                  'road_distance_m': 0.0, 'lanes': [], 'actions': []}
        if start == goal and start in self.areas:
            return result
        finish = object()

        def neighbors(lane):
            for next_lane, move in self.transitions.get(lane, ()):
                yield next_lane, self.edge_cost(lane, next_lane), move
            if lane in goals:
                yield finish, goals[lane], None

        if algorithm == 'astar':
            scale = self.heuristic_scale

            def heuristic(lane):
                if lane == finish:
                    return 0.0
                return min((scale * dist(self.midpoints[lane], self.midpoints[target]) + cost
                            for target, cost in goals.items()), default=0.0)

            route = astar(starts, finish, neighbors, heuristic)
        else:
            route = dijkstra(starts, finish, neighbors)
        if route is None:
            raise ValueError(f'No permitted route from {start} to {goal}')
        cost, lanes, actions = route
        result['road_distance_m'] = round(cost, 3)
        result['lanes'] = [{'id': ident, 'axis_direction': sign} for ident, sign in lanes[:-1]]
        result['actions'] = actions[:-1]
        return result


def load_planner(map_file=None, review_file=None):
    """Load the same map and reviews for both the CLI and the map window."""
    workspace_map = Path.cwd() / 'src/nav_driver/map/island_v06/partitions.geojson'
    map_path = map_file or workspace_map
    if map_file is None and not workspace_map.is_file():
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory('nav_driver'))
        map_path = share / 'map/island_v06/partitions.geojson'
    review_path = review_file or map_path.with_name('turn-reviews.json')
    if review_file is None and map_file is None and map_path != workspace_map:
        user_reviews = Path.home() / '.local/share/nav_driver/island_v06/turn-reviews.json'
        if user_reviews.is_file():
            review_path = user_reviews
    data = json.loads(map_path.expanduser().read_text(encoding='utf-8'))
    decisions = read_reviews(review_path.expanduser(), required=review_file is not None)['decisions']
    return data, IslandRoutePlanner(data, decisions)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('start', help='Lane, directed yellow section, junction or parking ID')
    parser.add_argument('goal', help='Lane, directed yellow section, junction or parking ID')
    parser.add_argument('--algorithm', choices=('dijkstra', 'astar'), default='dijkstra')
    parser.add_argument('--map', type=Path, help='Path to partitions.geojson')
    parser.add_argument('--reviews', type=Path, help='Path to turn-reviews.json')
    parser.add_argument('--output', type=Path, help='Write the route JSON to this file')
    args = parser.parse_args()
    try:
        _, planner = load_planner(args.map, args.reviews)
        result = planner.plan(args.start, args.goal, algorithm=args.algorithm)
        output = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
        if args.output:
            args.output.write_text(output, encoding='utf-8')
        else:
            print(output, end='')
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')


if __name__ == '__main__':
    main()
