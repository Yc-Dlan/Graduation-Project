#!/usr/bin/env python3
"""Export selectable Baylands road and path polygons from the local Fuel mesh."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from shapely.geometry import Polygon, mapping
from shapely.ops import unary_union


def export(mesh_path, world_path, output):
    root = ET.parse(mesh_path).getroot()
    ns = root.tag.split('}')[0] + '}'
    world = ET.parse(world_path).getroot().find('world')
    park = next(item for item in world.findall('include') if item.findtext('name') == 'park')
    offset = np.fromstring(park.findtext('pose'), sep=' ')[:2]
    surfaces = {}
    for kind, geometry_id in (
        ('road', 'Road-lib'), ('path', 'DirtPath-lib'), ('red_curb', 'Curb_Red-lib'),
        ('parking', 'Asphalt-lib'), ('parking_median', 'ParkingLotMedian-lib'),
        ('sidewalk', 'Sidewalk-lib'), ('concrete', 'Concrete-lib'),
        ('concrete_1', 'ConcreteGround_01-lib'), ('concrete_2', 'ConcreteGround_02-lib'),
        ('pebbled', 'ConcretePebbled-lib'),
    ):
        mesh = root.find(f".//{ns}geometry[@id='{geometry_id}']/{ns}mesh")
        source = mesh.find(f"{ns}vertices/{ns}input[@semantic='POSITION']").get('source')[1:]
        positions = mesh.findtext(f"{ns}source[@id='{source}']/{ns}float_array")
        vertices = np.fromstring(positions, sep=' ').reshape(-1, 3)
        triangles = []
        for node in root.iter(ns + 'node'):
            if node.find(f"{ns}instance_geometry[@url='#{geometry_id}']") is None:
                continue
            matrix = np.fromstring(node.findtext(ns + 'matrix'), sep=' ').reshape(4, 4)
            xy = ((vertices @ matrix[:3, :3].T + matrix[:3, 3])[:, :2] + offset).round(3)
            for group in mesh.findall(ns + 'triangles'):
                inputs = group.findall(ns + 'input')
                stride = max(int(item.get('offset')) for item in inputs) + 1
                column = next(int(item.get('offset')) for item in inputs
                              if item.get('semantic') == 'VERTEX')
                indices = np.fromstring(group.findtext(ns + 'p'), sep=' ', dtype=int)
                for face in xy[indices.reshape(-1, stride)[:, column].reshape(-1, 3)]:
                    triangle = Polygon(face)
                    if triangle.area > 1e-6:
                        triangles.append(triangle)
        if not triangles:
            raise ValueError(f'No triangles found for {geometry_id}')
        surfaces[kind] = unary_union(triangles)
    road = surfaces['road']
    curb = surfaces.pop('red_curb')
    # Close sub-decimetre seams in the red curb mesh to recover traffic islands.
    buffered = curb.buffer(0.1, resolution=4)
    curb_parts = buffered.geoms if buffered.geom_type == 'MultiPolygon' else [buffered]
    islands = []
    for part in curb_parts:
        for ring in part.interiors:
            interior = Polygon(ring)
            if interior.area > 3 and road.intersection(interior).area / interior.area > 0.98:
                islands.append(interior)
    road = road.difference(unary_union([buffered, *islands]))
    road_parts = road.geoms if road.geom_type == 'MultiPolygon' else [road]
    surfaces['road'] = unary_union([part for part in road_parts if part.area > 0.05])
    parking = surfaces.pop('parking')
    median = surfaces.pop('parking_median')
    lots = sorted(parking.geoms, key=lambda part: part.centroid.y, reverse=True)
    if len(lots) != 2:
        raise ValueError('Expected two asphalt parking lots in the Baylands mesh.')
    barriers = unary_union([buffered, median])
    for name, lot in zip(('parking_north', 'parking_south'), lots):
        selectable = lot.difference(barriers)
        parts = selectable.geoms if selectable.geom_type == 'MultiPolygon' else [selectable]
        surfaces[name] = unary_union([part for part in parts if part.area > 0.05])
    pale = unary_union([
        surfaces.pop(kind) for kind in ('sidewalk', 'concrete', 'concrete_1', 'concrete_2', 'pebbled')
    ])
    pale = pale.difference(unary_union([*surfaces.values(), barriers, *islands]))
    parts = pale.geoms if pale.geom_type == 'MultiPolygon' else [pale]
    surfaces['pale_paving'] = unary_union([part for part in parts if part.area > 0.05])
    output.write_text(json.dumps({
        'version': 1, 'frame_id': 'baylands', 'units': 'm', 'surfaces': {name: mapping(surface) for name, surface in surfaces.items()},
    }, separators=(',', ':')) + '\n')


if __name__ == '__main__':
    package = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh', type=Path, help='Fuel Baylands media/baylands_03.DAE')
    args = parser.parse_args()
    export(args.mesh, package / 'model/baylands/baylands.sdf',
           package / 'map/baylands-surfaces.json')
