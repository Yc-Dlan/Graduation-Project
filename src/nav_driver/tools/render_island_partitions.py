#!/usr/bin/env python3
"""Render the lane map and inspection views from the generated GeoJSON."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, PathPatch
from matplotlib.path import Path as DrawPath
from shapely import get_parts
from shapely.geometry import box, shape
from shapely.geometry.polygon import orient


WORKSPACE = Path(__file__).resolve().parents[3]
MAP = WORKSPACE/'src/nav_driver/map/island_v06/partitions.geojson'
OUTPUT = WORKSPACE/'docs/island_v06/lane-partitions.png'
COLORS = {'lane_1': '#238596', 'lane_2': '#5fb6c1', 'side_road_section': '#d9ac57',
          'junction': '#a787c6', 'parking': '#a1aec5', 'building': '#b9644b',
          'grass': '#e1ead9', 'water': '#e1eef1'}
INK = '#1b343c'
ARROWS = {'northbound': '↑', 'southbound': '↓', 'westbound': '←', 'eastbound': '→'}


def paint(ax, geometry, color, edge, *, zorder=1):
    for polygon in get_parts(geometry):
        polygon = orient(polygon)
        coords, codes = [], []
        for ring in (polygon.exterior, *polygon.interiors):
            pts = list(ring.coords)
            coords.extend(pts)
            codes.extend([DrawPath.MOVETO] + [DrawPath.LINETO]*(len(pts)-2) + [DrawPath.CLOSEPOLY])
        ax.add_patch(PathPatch(DrawPath(coords, codes), fc=color, ec=edge, lw=.33, zorder=zorder))


def view(ax, records, bounds, focus=None, *, labels=True):
    xmin, xmax, ymin, ymax = bounds
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), aspect='equal')
    ax.set_facecolor(COLORS['water'])
    ax.tick_params(length=0, labelsize=7, colors='#63797c', pad=3)
    for spine in ax.spines.values():
        spine.set_color('#ccdadd')
    clip = box(xmin, ymin, xmax, ymax)
    approach_lanes = {lane for fid, props, _ in records if fid == focus
                      for arm in props['approaches'] for lane in arm['lanes']}
    for kind in ('grass', 'parking', 'lane', 'side_road_section', 'junction', 'building'):
        for fid, props, geo in records:
            if props['kind'] != kind:
                continue
            x1, y1, x2, y2 = geo.bounds
            if x2 < xmin or x1 > xmax or y2 < ymin or y1 > ymax:
                continue
            color = COLORS[f'lane_{props["number"]}'] if kind == 'lane' else COLORS[kind]
            edge = color if kind == 'grass' else '#52686b'
            paint(ax, geo, color, edge)
            if fid in approach_lanes:
                visible = geo.intersection(clip)
                if visible.area > 2:
                    point = visible.representative_point()
                    direction = ARROWS.get(props.get('travel_direction'), '')
                    label = f'{props["number"]} {direction}'.strip()
                    ax.text(point.x, point.y, label, ha='center', va='center',
                            color='white' if props['number'] == 1 else INK,
                            weight='bold', fontsize=8)
            if labels and (focus == fid or (not focus and kind in ('building', 'parking'))):
                point = geo.representative_point()
                label = fid.removeprefix('BLD-')
                ax.text(point.x, point.y, label, ha='center', va='center',
                        color='white' if kind=='building' else INK,
                        weight='bold', fontsize=8 if focus else 5.7)
    for fid, props, geo in records:
        if props['kind'] != 'gate':
            continue
        active = props['adjacent_area'] == focus
        ax.plot(*geo.xy, c='#3d255e' if active else '#fbfcf7', lw=2.5 if active else .64,
                solid_capstyle='butt', zorder=4)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=MAP)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args()
    data = json.loads(args.input.read_text())
    records = [(f['id'], f['properties'], shape(f['geometry'])) for f in data['features']]
    fig = plt.figure(figsize=(13.6, 9.1), facecolor='#f7faf9')
    fig.text(.065, .953, 'Island V0.6  /  Lane partitions', color=INK, fontsize=22, weight='bold')
    fig.text(.065, .921, 'Road sections, shared junctions and building IDs', color='#51666d', fontsize=12)
    grid = fig.add_gridspec(2, 2, width_ratios=(2.25, 1), left=.06, right=.97,
                           top=.871, bottom=.112, wspace=.14, hspace=.27)
    full = fig.add_subplot(grid[:, 0])
    cross = fig.add_subplot(grid[0, 1])
    merge = fig.add_subplot(grid[1, 1])
    view(full, records, (-4, 244, -4, 223))
    full.set_title('Island overview', loc='left', color=INK, fontsize=11, pad=8)
    full.set(xlabel='World X (m)', ylabel='World Y (m)')
    view(cross, records, (107, 135, 125, 151), 'J19')
    cross.set_title('J19  /  Four straight approach cuts', loc='left', color=INK, fontsize=10, pad=7)
    view(merge, records, (166, 193, 85, 112), 'J65')
    merge.set_title('J65  /  Shared area at the angled junction', loc='left', color=INK, fontsize=10, pad=7)
    legend = [Patch(fc=COLORS[key], label=label) for key, label in (
        ('lane_1', 'Main lane 1'), ('lane_2', 'Main lane 2'), ('side_road_section', 'Unmarked side road'),
        ('junction', 'Shared junction'), ('parking', 'Parking'), ('building', 'Building'),
    )]
    legend.append(Line2D([0], [0], c='#3d255e', lw=2.5, label='Straight cut (detail)'))
    fig.legend(handles=legend, loc='lower center', bbox_to_anchor=(.5,.035), ncol=7,
               frameon=False, fontsize=9, labelcolor=INK)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=200)


if __name__ == '__main__':
    main()
