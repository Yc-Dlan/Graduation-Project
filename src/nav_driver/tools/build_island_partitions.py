#!/usr/bin/env python3
"""Partition Island V0.6 into lanes, road sections and independent junctions."""

import argparse
from collections import defaultdict
import gzip
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from shapely import get_parts
from shapely.affinity import rotate, translate
from shapely.geometry import LinearRing, LineString, Point, box, mapping, shape
from shapely.ops import polygonize, substring, unary_union
from shapely.strtree import STRtree


PACKAGE = Path(__file__).resolve().parents[1]
MAP = PACKAGE / 'map' / 'island_v06'
MODEL = PACKAGE / 'model' / 'island_v06'
# Distances follow the road axis. Clear the paved overlaps at J65/J69,
# and use equal offsets on the four sides of J19 while retaining the J22 connector.
GATE_OVERRIDES = {
    ('D04:2', 1): 16.5, ('D06:4', 0): 13.0, ('D09:1', 0): 9.0,
    ('M02:4', 0): 3.2, ('M02:4', 1): 4.75, ('M02:5', 0): 4.75,
    ('M03:4', 1): 4.75, ('M03:5', 0): 4.75,
}
GEOMETRY_TOLERANCE = .003
OUTER_RING = 'M01'
VERTICAL_MAIN_ROADS = {'M02', 'M04', 'M05'}
HORIZONTAL_MAIN_ROAD = 'M03'
# The second value is the allowed deviation from the nominal heading change.
STANDARD_MOVEMENTS = {
    'straight': (0, 20), 'follow': (0, 55),
    'left': (90, 25), 'right': (-90, 25), 'u_turn': (180, 20),
}
MIN_EXIT_SEPARATION_DEG = 5


def ring_forward_is_clockwise(edges):
    segments = {e['from_node']: e for e in edges.values() if e['road_id'] == OUTER_RING}
    first = node = min(segments)
    ring = []
    for _ in range(len(segments)):
        edge = segments.pop(node)
        ring.extend(edge['centerline_xy_m'])
        node = edge['to_node']
    if node != first or Point(ring[0]).distance(Point(ring[-1])) > GEOMETRY_TOLERANCE:
        raise ValueError(f'{OUTER_RING}: reference axes must form a closed circuit')
    return not LinearRing(ring).is_ccw


def main_lane_direction(road_id, axis, number, clockwise_sign):
    if road_id == OUTER_RING:
        if number == 1:
            return 'clockwise', clockwise_sign
        return 'counterclockwise', -clockwise_sign

    (ax, ay), (bx, by) = axis.coords[0], axis.coords[-1]
    if road_id in VERTICAL_MAIN_ROADS and abs(bx - ax) < GEOMETRY_TOLERANCE and by != ay:
        # When the reference points north, its left-hand lane is L2.
        points_north = by > ay
        northbound = number == (2 if points_north else 1)
        return ('northbound' if northbound else 'southbound',
                1 if northbound == points_north else -1)
    if road_id == HORIZONTAL_MAIN_ROAD and abs(by - ay) < GEOMETRY_TOLERANCE and bx != ax:
        points_east = bx > ax
        eastbound = number == (2 if points_east else 1)
        return ('eastbound' if eastbound else 'westbound',
                1 if eastbound == points_east else -1)
    raise ValueError(f'{road_id}: no direction rule matches this main-road axis')


def polygons(geometry):
    return [item for item in get_parts(geometry) if item.geom_type == 'Polygon' and item.area > 1e-7]


def extend(line, margin):
    ax, ay = line.coords[0]
    bx, by = line.coords[-1]
    dx, dy = (bx - ax) / line.length, (by - ay) / line.length
    return LineString([(ax - margin * dx, ay - margin * dy),
                       *line.coords[1:-1], (bx + margin * dx, by + margin * dy)])


def gate_candidates(road, widths, edges, axes, junctions):
    axis_ids = list(axes)
    index = STRtree(list(axes.values()))
    options = {}
    for key, edge in edges.items():
        axis = axes[key]
        width = widths[edge['road_id']]
        for end, field in enumerate(('from_node', 'to_node')):
            if edge[field] not in junctions:
                continue
            limit = axis.length * .48
            ideal = min(limit, width / 2 + 2.1)
            distances = {min(limit, 2 + i*.25) for i in range(int(max(0, limit-2)*4)+2)}
            distances.add(ideal)
            if (key, end) in GATE_OVERRIDES:
                distances = {GATE_OVERRIDES[key, end]}
            candidates = []
            for distance in sorted(distances):
                if distance > 35:
                    continue
                station = axis.length-distance if end else distance
                center = axis.interpolate(station)
                start, stop = (axis.interpolate(station + offset) for offset in (-.16, .16))
                norm = start.distance(stop)
                nx, ny = (start.y-stop.y)/norm, (stop.x-start.x)/norm
                ray = LineString([(center.x-45*nx, center.y-45*ny),
                                  (center.x+45*nx, center.y+45*ny)])
                parts = [p for p in get_parts(road.intersection(ray))
                         if p.geom_type == 'LineString' and p.distance(center) < 1e-6]
                if not parts:
                    continue
                cut = max(parts, key=lambda item: item.length)
                conflicts = sum(axis_ids[i] != key for i in index.query(cut, predicate='intersects'))
                cost = (15 * conflicts + 2 * abs(cut.length-width)/width
                        + .10*abs(distance-ideal) + .15*max(0, distance-ideal))
                candidates.append((cost, cut, station))
            if not candidates:
                raise ValueError(f'No cross-section for {key}, end {end}')
            options[key, end] = sorted(candidates, key=lambda candidate: candidate[0])
    return options


def split_road(road, edges, widths, junctions):
    axes = {key: LineString(edge['centerline_xy_m']) for key, edge in edges.items()}
    options = gate_candidates(road, widths, edges, axes, junctions)
    gates, stations = {}, {}
    for key, candidates in sorted(options.items(), key=lambda pair: -pair[1][0][0]):
        _, cut, station = min(candidates, key=lambda option: option[0] + 12*sum(
            option[1].crosses(other) for other in gates.values()
        ))
        gates[key], stations[key] = cut, station
    mesh = unary_union([road.boundary, *(extend(gate, .001) for gate in gates.values())])
    faces = [f for f in polygonize(mesh) if f.area > 1e-7 and road.covers(f.representative_point())]
    index = STRtree(faces)
    owned = {}
    for key, point in {**junctions, **{
        key: axis.interpolate((stations.get((key, 0), 0)
                               + stations.get((key, 1), axis.length)) / 2)
        for key, axis in axes.items()
    }}.items():
        match = index.query(point, predicate='covered_by')
        if len(match) != 1 or int(match[0]) in owned:
            raise ValueError(f'{key}: road cells do not have distinct owners')
        owned[int(match[0])] = key
    if len(owned) != len(faces) or abs(sum(f.area for f in faces)-road.area) > .001:
        raise ValueError('Road partition leaves uncovered or unassigned pavement')
    return {key: faces[i] for i, key in owned.items()}, axes, gates, stations


def split_lanes(face, axis, first, last):
    divider = extend(substring(axis, first, last), .025)
    mesh = unary_union([face.boundary, divider])
    halves = [p for p in polygonize(mesh) if p.area > 1e-7 and face.covers(p.representative_point())]
    if len(halves) != 2 or abs(sum(p.area for p in halves) - face.area) > .001:
        raise ValueError('Main-road centerline does not divide its section')
    mid = (first + last) / 2
    a, b = (axis.interpolate(mid + offset) for offset in (-.1, .1))
    center = axis.interpolate(mid)
    length = a.distance(b)
    right = Point(center.x + .4*(b.y-a.y)/length, center.y - .4*(b.x-a.x)/length)
    # Lane 1 is right of the source axis, lane 2 left. Numbering alone sets no traffic rule.
    return halves if halves[0].covers(right) else halves[::-1]


def buildings():
    for include in ET.parse(MODEL/'island_v06_houses/model.sdf').iter('include'):
        instance = include.findtext('name')
        asset = include.findtext('uri').removeprefix('model://')
        x, y, _, _, _, yaw = map(float, include.findtext('pose').split())
        size = ET.parse(MODEL/asset/'model.sdf').findtext('.//collision/geometry/box/size')
        width, depth, _ = map(float, size.split())
        sector, number, _ = instance.split('_', 2)
        footprint = translate(rotate(box(-width/2, -depth/2, width/2, depth/2),
                                     yaw, origin=(0, 0), use_radians=True), x, y)
        yield feature(f'BLD-{sector.upper()}-{int(number):02d}', 'building', footprint,
                      instance=instance, building_use=None, xy_m=[x, y], yaw_rad=yaw)


def feature(key, kind, geometry, **attributes):
    return {'type': 'Feature', 'id': key, 'geometry': mapping(geometry),
            'properties': {'kind': kind, **attributes}}


def traffic_endpoints(section, lane_ids, lane_signs, end):
    streams = (list(zip(lane_ids, lane_signs)) if lane_ids else [(section, 1), (section, -1)])
    incoming_sign = 1 if end else -1

    def streams_with_sign(sign):
        return [{'id': key, 'axis_direction': allowed} for key, allowed in streams if allowed == sign]

    return streams_with_sign(incoming_sign), streams_with_sign(-incoming_sign)


def select_standard_movements(movements):
    """Select a unique standard maneuver per entry without granting access."""
    choices = defaultdict(list)
    for movement in movements:
        if movement['status'] == 'forbidden':
            continue
        nominal, tolerance = STANDARD_MOVEMENTS[movement['maneuver_hint']]
        error = abs(math.remainder(movement['heading_change_deg'] - nominal, 360))
        if error <= tolerance:
            incoming = movement['incoming']
            key = (incoming['id'], incoming['axis_direction'], movement['maneuver_hint'])
            choices[key].append((error, movement))
    for options in choices.values():
        options.sort(key=lambda item: item[0])
        best_error, best = options[0]
        if len(options) > 1 and options[1][0] - best_error < MIN_EXIT_SEPARATION_DEG:
            continue
        best['status'] = 'auto_selected'
        best['heading_error_deg'] = round(best_error, 1)


def movement_candidates(approaches, tangents, restrictions):
    """Enumerate movements and preselect geometrically standard combinations."""
    movements = []
    for entry in approaches:
        for incoming in entry['incoming']:
            for departure in approaches:
                for outgoing in departure['outgoing']:
                    entry_key = f"{entry['section']}:{incoming['axis_direction']:+d}"
                    exit_key = f"{departure['section']}:{outgoing['axis_direction']:+d}"
                    reason = restrictions.get((entry_key, exit_key))
                    heading_in = tangents[entry['gate']]
                    heading_out = tangents[departure['gate']]
                    if incoming['axis_direction'] == -1:
                        heading_in += math.pi
                    if outgoing['axis_direction'] == -1:
                        heading_out += math.pi
                    angle = math.degrees(math.remainder(heading_out - heading_in, math.tau))
                    if entry['section'] == departure['section']:
                        hint = 'u_turn'
                    elif (entry['section'].rsplit(':', 1)[0] == departure['section'].rsplit(':', 1)[0]
                          and incoming['axis_direction'] == outgoing['axis_direction'] and abs(angle) > 5):
                        hint = 'follow'
                    elif abs(angle) <= 30:
                        hint = 'straight'
                    else:
                        hint = 'left' if angle > 0 else 'right'
                    movements.append({
                        'incoming': incoming,
                        'outgoing': outgoing,
                        'maneuver_hint': hint,
                        'incoming_heading_deg': round(math.degrees(heading_in) % 360, 3),
                        'outgoing_heading_deg': round(math.degrees(heading_out) % 360, 3),
                        'heading_change_deg': round(angle, 1),
                        'status': 'forbidden' if reason is not None else 'unreviewed',
                        **({'reason': reason} if reason is not None else {}),
                    })
    select_standard_movements(movements)
    return movements


def build():
    with gzip.open(MAP/'source.json.gz', 'rt', encoding='utf-8') as source:
        data = json.load(source)
    surfaces = {key: shape(value) for key, value in data['surfaces'].items()}
    # Close numerical seams between neighboring material meshes only.
    road = surfaces['road'].union(surfaces['path']).buffer(.00001).buffer(-.00001)
    junctions = {j['id']: Point(j['xy_m']) for j in data['junctions']}
    widths = {r['id']: r['width_m'] for r in data['roads']}
    edges = {e['id'].rsplit(':', 1)[0]: e for e in data['edges'] if e['kind'] != 'parking_access'}
    clockwise_sign = 1 if ring_forward_is_clockwise(edges) else -1
    cells, axes, gates, stations = split_road(road, edges, widths, junctions)
    topology = defaultdict(list)
    tangents = {}
    restrictions = defaultdict(dict)
    for restriction in data['forbidden_transitions']:
        restrictions[restriction['junction']][restriction['incoming'], restriction['outgoing']] = restriction['reason']
    sections, features = [], []
    parking = {p['id']: surfaces[key] for p, key in zip(
        data['parking_lots'], ('parking_west', 'parking_east'))}
    for key, e in edges.items():
        face, axis = cells[key], axes[key]
        first, last = stations.get((key, 0), 0), stations.get((key, 1), axis.length)
        if last <= first:
            raise ValueError(f'{key}: overlapping junction cuts')
        kind = 'main_road_section' if e['kind'] == 'main' else 'side_road_section'
        endpoints = []
        lane_ids = []
        lane_signs = []
        if kind == 'main_road_section':
            try:
                halves = split_lanes(face, axis, first, last)
            except ValueError as exc:
                raise ValueError(f'{key}: {exc}') from exc
            lane_ids = [f'{key}/L1', f'{key}/L2']
            for number, half in enumerate(halves, 1):
                direction, sign = main_lane_direction(e['road_id'], axis, number, clockwise_sign)
                lane_signs.append(sign)
                features.append(feature(lane_ids[number-1], 'lane', half, parent=key, number=number,
                                        travel_direction=direction, allowed_axis_directions=[sign]))
        for end, field in enumerate(('from_node', 'to_node')):
            node = e[field]
            if node in junctions:
                gate = gates[key, end]
                # The cut belongs to the road section AND the junction, end to end.
                for polygon in (face, cells[node]):
                    if gate.difference(polygon.boundary.buffer(GEOMETRY_TOLERANCE)).length > .01:
                        raise ValueError(f'{key}/{node}: cut is not a shared boundary')
            else:
                node_id = next(e2['to_node'] for e2 in data['edges'] if e2['from_node'] == node
                               and e2['kind'] == 'parking_access')
                gate = face.boundary.intersection(parking[node_id].boundary.buffer(.00005))
                gate = max((g for g in get_parts(gate) if g.geom_type == 'LineString'), key=lambda g: g.length)
                gate = LineString([gate.coords[0], gate.coords[-1]])
                node = node_id
            gate_id = f'{key}/G{end+1}'
            incoming, outgoing = traffic_endpoints(key, lane_ids, lane_signs, end)
            link = {'section': key, 'gate': gate_id, 'end': 'start' if not end else 'end',
                    'lanes': lane_ids, 'incoming': incoming, 'outgoing': outgoing}
            station = stations.get((key, end), axis.project(gate.interpolate(.5, normalized=True)))
            a, b = (axis.interpolate(min(axis.length, max(0, station + delta))) for delta in (-.16, .16))
            tangents[gate_id] = math.atan2(b.y-a.y, b.x-a.x)
            topology[node].append(link)
            endpoints.append({'area': node, 'gate': gate_id})
            features.append(feature(gate_id, 'gate', LineString([gate.coords[0], gate.coords[-1]]),
                                    section=key, adjacent_area=node))
        traffic = {'travel_direction': 'bidirectional', 'allowed_axis_directions': [1, -1]} if not lane_ids else {}
        sections.append(feature(key, kind, face, parent=e['road_id'], lane_ids=lane_ids,
                                endpoints=endpoints, reference_axis_xy_m=list(substring(axis, first, last).coords),
                                **traffic))
    for key, point in junctions.items():
        features.append(feature(key, 'junction', cells[key], center_xy_m=list(point.coords[0]),
                                approaches=topology[key], arm_count=len(topology[key]),
                                movement_candidates=movement_candidates(topology[key], tangents, restrictions[key])))
    for key, area in parking.items():
        features.append(feature(key, 'parking', area, approaches=topology[key]))
    features.extend(buildings())
    grass = surfaces['land'].difference(road.union(unary_union(list(parking.values()))))
    for i, polygon in enumerate(sorted(polygons(grass), key=lambda p: (-p.area, *p.bounds)), 1):
        features.append(feature(f'G{i:03d}', 'grass', polygon))
    sea = ET.parse(MODEL/'island_v06_terrain/meshes/sea.dae').findtext(
        ".//{*}source[@id='sea-pos']/{*}float_array")
    vertices = list(map(float, sea.split()))
    xs, ys = vertices[::3], vertices[1::3]
    water = box(min(xs), min(ys), max(xs), max(ys)).difference(surfaces['land'])
    features.append(feature('W01', 'water', water))
    return {
        'type': 'FeatureCollection', 'frame_id': 'island_v06', 'units': 'm', 'schema_version': 1,
        'road_groups': data['roads'], 'forbidden_transitions': data['forbidden_transitions'],
        'features': sections + features,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=MAP/'partitions.geojson')
    args = parser.parse_args()
    result = build()
    args.output.write_text(json.dumps(result, ensure_ascii=False, separators=(',', ':'))+'\n')
    print(f'Saved {len(result["features"])} features to {args.output}')


if __name__ == '__main__':
    main()
