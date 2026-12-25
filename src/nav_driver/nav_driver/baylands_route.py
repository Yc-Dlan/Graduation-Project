"""Plan a Baylands route through the annotated vehicle connections and maneuvers."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
import math

from shapely.geometry import LineString, Point, shape
from shapely.ops import nearest_points
from shapely.prepared import prep

from .baylands_lanes import DESTINATION_ONLY, parts


@dataclass(frozen=True)
class RouteStep:
    section: str
    action: str
    entry: str | None
    exit: str | None
    distance_m: float
    points: tuple


@dataclass(frozen=True)
class Route:
    steps: tuple
    points: tuple
    distance_m: float


def shortest(start, terminal, successors, estimate=lambda _: 0):
    """Return the least-cost state sequence, or an empty sequence if unreachable."""
    tickets = count()
    frontier = [(estimate(start), next(tickets), 0, start)]
    costs = {start: 0}
    parents = {start: None}
    while frontier:
        _, _, cost, state = heappop(frontier)
        if cost != costs[state]:
            continue
        if terminal(state):
            path = []
            while state is not None:
                path.append(state)
                state = parents[state]
            return path[::-1]
        for neighbor, weight in successors(state):
            total = cost + weight
            if total < costs.get(neighbor, math.inf):
                parents[neighbor] = state
                costs[neighbor] = total
                heappush(frontier, (total + estimate(neighbor), next(tickets), total, neighbor))
    return []


def within_section(polygon, start, end):
    if start == end:
        return [start]
    # Edge points are computed independently on each polygon.
    covers = prep(polygon.buffer(1e-6)).covers

    def visible(a, b):
        return covers(LineString([a, b]))

    if visible(start, end):
        return [start, end]

    vertices = tuple(dict.fromkeys(
        xy for region in parts(polygon, 'Polygon')
        for ring in (region.exterior, *region.interiors)
        for xy in ring.coords[:-1]
    ))

    def successors(point):
        return ((other, math.dist(point, other)) for other in (end, *vertices)
                if other != point and visible(point, other))

    return shortest(start, lambda point: point == end, successors, lambda point: math.dist(point, end))


class BaylandsRouter:
    def __init__(self, document):
        defaults = document.data.get('vehicle_access_defaults', {})
        self.sections = {
            section['id']: section for section in document.segments
            if section.get('vehicle_access', defaults.get(section['surface'], 'allowed'))
            in ('allowed', DESTINATION_ONLY)
        }
        self.regions = {key: shape(section['geometry']) for key, section in self.sections.items()}
        self.links = {key: {} for key in self.sections}
        self.edge_actions = {}
        self.maneuvers = {}
        for key, section in self.sections.items():
            if section.get('method') == 'junction':
                self.maneuvers[key] = {
                    (item['from'], item['to']): item['action']
                    for item in section.get('maneuvers', [])
                }
            for link in section.get('connections', []):
                neighbor = link['section_id']
                if neighbor not in self.sections:
                    continue
                lines = list(parts(shape(link['boundary']), 'LineString'))
                if not lines:
                    continue
                middle = max(lines, key=lambda line: line.length).interpolate(0.5, normalized=True)
                a = tuple(nearest_points(middle, self.regions[key])[1].coords[0])
                b = tuple(nearest_points(middle, self.regions[neighbor])[1].coords[0])
                self.links[key][neighbor] = a
                self.links[neighbor][key] = b
                if 'action' in link:
                    self.edge_actions[key, neighbor] = link['action']

    def locate(self, xy, *, start=False):
        point = Point(xy)
        candidates = [key for key, region in self.regions.items() if region.covers(point)]
        if not candidates:
            raise ValueError('Choose a point on an open road, parking area or destination.')
        for key in candidates:
            if not start or self.sections[key].get('vehicle_access') != DESTINATION_ONLY:
                return key
        raise ValueError(f'{candidates[0]} can only be used as a destination.')

    def plan(self, start, goal):
        origin = self.locate(start, start=True)
        target = self.locate(goal)

        def successors(state):
            entry, current = state
            if current == target or self.sections[current].get('vehicle_access') == DESTINATION_ONLY:
                return
            incoming = start if entry is None else self.links[current][entry]
            for exit_id, outgoing in self.links[current].items():
                if exit_id == entry:
                    continue
                if entry is not None and current in self.maneuvers and (
                    entry, exit_id
                ) not in self.maneuvers[current]:
                    continue
                cost = math.dist(incoming, outgoing)
                cost += math.dist(outgoing, self.links[exit_id][current])
                if exit_id == target:
                    cost += math.dist(self.links[exit_id][current], goal)
                yield (current, exit_id), max(0.01, cost)

        states = shortest((None, origin), lambda state: state[1] == target, successors)
        if not states:
            raise ValueError(f'No permitted route from {origin} to {target}.')

        points = []
        steps = []
        distance = 0.0
        for index, (entry, current) in enumerate(states):
            exit_id = states[index + 1][1] if index + 1 < len(states) else None
            incoming = start if entry is None else self.links[current][entry]
            outgoing = goal if exit_id is None else self.links[current][exit_id]
            section_points = within_section(self.regions[current], incoming, outgoing)
            if not section_points:
                raise ValueError(f'The route cannot connect the selected points inside {current}.')
            if points:
                distance += math.dist(points[-1], section_points[0])
            steps.append(RouteStep(
                current,
                self.maneuvers.get(current, {}).get(
                    (entry, exit_id), self.edge_actions.get((current, exit_id), 'FOLLOW')
                ),
                entry, exit_id, distance, tuple(section_points),
            ))
            distance += sum(math.dist(a, b) for a, b in zip(section_points, section_points[1:]))
            for point in section_points:
                if not points or math.dist(points[-1], point) > 1e-8:
                    points.append(point)
        steps.append(RouteStep(target, 'STOP', states[-1][0], None, distance, (goal,)))
        return Route(tuple(steps), tuple(points), distance)
