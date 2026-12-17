#!/usr/bin/env python3
"""Generate the reproducible Gazebo autonomy cases and audit their drive logs."""

import argparse
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path

from shapely.geometry import LineString, Point
from shapely.ops import unary_union

from nav_driver.baylands_lanes import LaneDocument
from nav_driver.baylands_route import BaylandsRouter
from nav_driver.prius_trajectory import build_trajectory, clearance_polygon


def cases(router):
    def centre(section):
        return tuple(router.regions[section].representative_point().coords[0])

    demo = router.plan(centre('L012'), centre('J071'))
    first_leg = LineString(demo.points[:2])
    straight = router.plan(demo.points[0], tuple(first_leg.interpolate(12).coords[0]))
    long_route = router.plan(centre('L005'), centre('L006'))
    long_trajectory = build_trajectory(router, long_route)
    peak = max(long_trajectory, key=lambda row: abs(row[4]))[0]
    first = min(long_trajectory, key=lambda row: abs(row[0] - (peak - 17)))[1:3]
    last = min(long_trajectory, key=lambda row: abs(row[0] - (peak + 23)))[1:3]
    curve = router.plan(tuple(first), tuple(last))
    parking = centre('L092')
    near = (-57., 148.)
    return {'straight': (straight, .11), 'curve': (curve, 0), 'demo': (demo, 0),
            'fault': (straight, 0), 'parking_near': (router.plan(parking, near), 0),
            'parking_center': (router.plan(parking, centre('L002')), 0),
            'parking_reverse': (router.plan(near, parking), 0)}


def write_cases(router, output):
    output.mkdir(parents=True, exist_ok=True)
    for name, (route, yaw_offset) in cases(router).items():
        trajectory = build_trajectory(router, route)
        _, x, y, yaw, _, _ = trajectory[0]
        data = {
            'frame_id': 'baylands', 'units': 'm', 'vehicle': 'prius',
            'spawn': {'x': x, 'y': y, 'z': 1.1, 'yaw_rad': yaw + yaw_offset},
            'goal': trajectory[-1][1:3], 'points': route.points,
            'trajectory': trajectory, 'steps': [asdict(step) for step in route.steps],
        }
        path = output / f'{name}.json'
        path.write_text(json.dumps(data) + '\n', encoding='utf-8')
        print(f'{path}  {trajectory[-1][0]:.2f} m')


def audit(router, output, names):
    failures = []
    for name in names:
        route = json.loads((output / f'{name}.json').read_text())
        reference = LineString([row[1:3] for row in route['trajectory']])
        sections = {step['section'] for step in route['steps']}
        corridor = unary_union([router.regions[key] for key in sections]).buffer(.025).buffer(-.023)
        with (output / f'{name}.csv').open(newline='', encoding='utf-8') as data:
            samples = [row for row in csv.DictReader(data) if row['state'] in ('driving', 'arrived')]
        if not samples:
            raise ValueError(f'{name} has no driving samples')
        actual = [(float(row['x_m']), float(row['y_m']), float(row['yaw_rad'])) for row in samples]
        body = [clearance_polygon(*pose) for pose in actual]
        departures = sum(not corridor.covers(footprint) for footprint in body)
        err = max(reference.distance(Point(x, y)) for x, y, _ in actual)
        goal = float(samples[-1]['goal_error_m'])
        speed = abs(float(samples[-1]['speed_mps']))
        steering = max(abs(float(row['steering_rad'])) for row in samples)
        passed = (samples[-1]['state'] == 'arrived' and speed < .08 and goal < .35
                  and err < .35 and departures == 0)
        if not passed:
            failures.append(name)
        print(f'{name}: {"PASS" if passed else "FAIL"}, stop error {goal:.3f} m, '
              f'max lateral error {err:.3f} m, max steering {math.degrees(steering):.1f} deg, '
              f'out-of-corridor samples {departures}')
    return int(bool(failures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--audit', action='store_true')
    parser.add_argument('--parking', action='store_true', help='Audit the three parking exit cases.')
    args = parser.parse_args()
    maps = Path(__file__).resolve().parents[1] / 'map'
    router = BaylandsRouter(LaneDocument(maps / 'baylands-surfaces.json', maps / 'baylands_lanes.json'))
    if args.audit:
        names = ('parking_near', 'parking_center', 'parking_reverse') if args.parking else ('straight', 'curve', 'demo')
        return audit(router, args.output, names)
    write_cases(router, args.output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
