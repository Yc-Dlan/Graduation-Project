#!/usr/bin/env python3
"""Plot a global route JSON on the island lane map."""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
from shapely import get_parts
from shapely.geometry import LineString, shape

from render_island_partitions import INK, MAP, paint, view


BLUE, START, GOAL = '#075cce', '#087e60', '#c73b3a'
ACTIONS = {'left': 'Turn left', 'right': 'Turn right', 'follow': 'Follow road',
           'straight': 'Go straight', 'u_turn': 'U-turn'}


def gate_point(features, area, role, lane):
    props, _ = features[area]
    approach = next(a for a in props['approaches'] if lane in a[role])
    gate = features[approach['gate']][1]
    surface = features[lane['id']][1]
    pieces = get_parts(gate.intersection(surface.buffer(.004)))
    cut = max((p for p in pieces if p.length > .01), key=lambda p: p.length, default=gate)
    return cut.interpolate(.5, normalized=True)


def render(records, route):
    features = {fid: (props, geo) for fid, props, geo in records}
    lanes = route['lanes']
    endpoints = []
    for ident, index, role in ((route['start'], 0, 'outgoing'), (route['goal'], -1, 'incoming')):
        if not lanes:
            point = features[ident][1].representative_point()
        elif ident in features and 'approaches' in features[ident][0]:
            point = gate_point(features, ident, role, lanes[index])
        else:
            point = features[lanes[index]['id']][1].representative_point()
        endpoints.append(point)

    fig = plt.figure(figsize=(13, 6.1), facecolor='#f7faf9')
    fig.text(.055, .937, f"{route['start']}  →  {route['goal']}", color=INK, fontsize=25, weight='bold')
    fig.text(.055, .884, f"Island V0.6   ·   {route['road_distance_m']:.1f} m along roads"
             f"   ·   {len(lanes)} lane sections", color='#51666d', fontsize=12)
    grid = fig.add_gridspec(1, 2, width_ratios=(2.5, 1), left=.055, right=.96,
                           top=.81, bottom=.14, wspace=.18)
    ax, sidebar = fig.add_subplot(grid[0, 0]), fig.add_subplot(grid[0, 1])
    bounds = [features[lane['id']][1].bounds for lane in lanes]
    bounds.extend(p.bounds for p in endpoints)
    left, bottom, right, top = zip(*bounds)
    margin = max(12, .12*max(max(right)-min(left), max(top)-min(bottom)))
    view(ax, records, (min(left)-margin, max(right)+margin, min(bottom)-margin, max(top)+margin),
         labels=False)
    ax.set(xlabel='World X (m)', ylabel='World Y (m)')
    for lane in lanes:
        ident = lane['id']
        props, surface = features[ident]
        paint(ax, surface, BLUE, BLUE, zorder=5)
        center = surface.representative_point()
        section = props['parent'] if props['kind'] == 'lane' else ident
        axis = LineString(features[section][0]['reference_axis_xy_m'])
        s = axis.project(center)
        before, after = axis.interpolate(max(0, s-1)), axis.interpolate(s+1)
        dx = (after.x-before.x)*lane['axis_direction']
        dy = (after.y-before.y)*lane['axis_direction']
        ax.annotate('', (center.x+dx, center.y+dy), (center.x-dx, center.y-dy),
                    arrowprops={'arrowstyle': '-|>', 'color': 'white', 'lw': 1.35,
                                'shrinkA': 0, 'shrinkB': 0}, zorder=7)
    for number, move in enumerate(route['actions'], 1):
        junction = move['junction']
        a = gate_point(features, junction, 'incoming', move['incoming'])
        b = gate_point(features, junction, 'outgoing', move['outgoing'])
        ax.plot((a.x, b.x), (a.y, b.y), c=BLUE, lw=2.1, ls=(0, (2, 1)), zorder=6)
        ax.annotate(f'{number}  {junction}', features[junction][0]['center_xy_m'], xytext=(0, -13),
                    textcoords='offset points', ha='center', va='top', fontsize=9,
                    color=INK, weight='bold', bbox={'fc': 'white', 'ec': 'none', 'pad': 2}, zorder=8)
    for ident, point, marker, color, offset in zip(
        (route['start'], route['goal']), endpoints, ('o', 's'), (START, GOAL), (-8, 8)
    ):
        ax.scatter(point.x, point.y, s=65, marker=marker, fc=color, ec='white', zorder=9)
        ax.annotate(ident, (point.x, point.y), xytext=(offset, 0),
                    textcoords='offset points', ha='left' if offset > 0 else 'right',
                    va='center', fontsize=9, color=color, weight='bold',
                    bbox={'fc': 'white', 'ec': 'none', 'pad': 2}, zorder=10)

    sidebar.set_axis_off()
    sidebar.set_title('Driving sequence', loc='left', color=INK, fontsize=12, pad=9, weight='bold')
    rows = [(f"Start  {route['start']}", '', START)]
    rows.extend((f"{n}.  {move['junction']}  ·  {ACTIONS[move['action']]}",
                 f"→  {move['outgoing']['id']}", INK)
                for n, move in enumerate(route['actions'][:8], 1))
    remaining = len(route['actions']) - 8
    if remaining > 0:
        rows.append((f'+ {remaining} more in route JSON', '', INK))
    rows.append((f"Finish  {route['goal']}", '', GOAL))
    for i, (title, target, color) in enumerate(rows):
        y = .95-i*min(.16, .91/len(rows))
        sidebar.text(0, y, title, fontsize=10.5, color=color, weight='bold', va='top')
        if target:
            sidebar.text(.06, y-.042, target, fontsize=9, color='#51666d', va='top')
    fig.text(.055, .04, 'Blue: route lane   ·   White arrows: travel direction   ·   '
             'Dashes: schematic connection through a junction', fontsize=10, color='#51666d')
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path)
    parser.add_argument('--map', type=Path, default=MAP)
    parser.add_argument('--output', type=Path, default=Path('island_route.png'))
    args = parser.parse_args()
    data = json.loads(args.map.read_text(encoding='utf-8'))
    route = json.loads(args.route.read_text(encoding='utf-8'))
    if data['frame_id'] != route['frame_id']:
        parser.error('The route and map must use the same coordinate frame.')
    records = [(f['id'], f['properties'], shape(f['geometry'])) for f in data['features']]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    render(records, route).savefig(args.output, dpi=165)


if __name__ == '__main__':
    main()
