"""Clip two cross-sections against Baylands surfaces and persist numbered sections."""

import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from shapely.geometry import LineString, Point, Polygon, mapping, shape
from shapely.ops import polygonize, unary_union


EPSILON = 0.0001  # Metres, for noding intersections against the source boundary.


def parts(geometry, kind):
    if geometry.is_empty:
        return
    if geometry.geom_type == kind:
        yield geometry
    elif hasattr(geometry, 'geoms'):
        for child in geometry.geoms:
            yield from parts(child, kind)


def extended_line(first, second, reach):
    x, y = first
    dx, dy = second[0] - x, second[1] - y
    length = math.hypot(dx, dy)
    return LineString([
        (x - reach * dx / length, y - reach * dy / length),
        (second[0] + reach * dx / length, second[1] + reach * dy / length),
    ])


def cross_section(surface, first, second):
    if math.dist(first, second) < 0.05:
        raise ValueError('Choose two distinct points at least 5 cm apart.')
    a, b = Point(first), Point(second)
    if not surface.covers(a) or not surface.covers(b):
        raise ValueError('Both points must be on the selected surface.')
    xmin, ymin, xmax, ymax = surface.bounds
    line = extended_line(first, second, math.hypot(xmax - xmin, ymax - ymin) + 1)
    for edge in parts(surface.intersection(line), 'LineString'):
        if (edge.distance(a) <= EPSILON and edge.distance(b) <= EPSILON
                and surface.contains(edge.interpolate(0.5, normalized=True))):
            return {'points': [first, second], 'edge': [edge.coords[0], edge.coords[-1]]}
    raise ValueError('The line crosses a gap. Pick both points on the same strip of road.')


def enclosed_sections(surface, first, second):
    edges = [LineString(cut['edge']) for cut in (first, second)]
    if edges[0].distance(edges[1]) <= EPSILON:
        raise ValueError('The two cuts must be separated and must not cross.')
    cutters = [extended_line(*cut['edge'], EPSILON) for cut in (first, second)]
    faces = []
    for polygon in parts(surface, 'Polygon'):
        if not all(polygon.covers(edge.interpolate(0.5, normalized=True)) for edge in edges):
            continue
        graph = unary_union([polygon.boundary, *cutters])
        edge_bands = [edge.buffer(EPSILON) for edge in edges]
        for face in polygonize(graph):
            if (face.area >= 0.05 and polygon.covers(face.representative_point())
                    and all(face.boundary.intersection(band).length >= edge.length * 0.98
                            for band, edge in zip(edge_bands, edges))):
                faces.append(face)
    if not faces:
        raise ValueError('These cuts do not enclose a section. Try a second cut on the same strip.')
    return faces


class LaneDocument:
    def __init__(self, surface_path, output):
        source = surface_path.read_bytes()
        metadata = json.loads(source)
        self.surfaces = {name: shape(data) for name, data in metadata['surfaces'].items()}
        self.output = Path(output)
        self.identity = {
            'version': 1, 'frame_id': metadata['frame_id'], 'units': metadata['units'],
            'surfaces_sha256': hashlib.sha256(source).hexdigest(),
        }
        self.data = {**self.identity, 'next_id': 1, 'segments': [], 'pending': None}
        if self.output.exists():
            saved = json.loads(self.output.read_text())
            if any(saved.get(key) != value for key, value in self.identity.items()):
                raise ValueError('Saved annotations use a different surface map or format.')
            if not isinstance(saved.get('segments'), list) or not isinstance(saved.get('next_id'), int):
                raise ValueError('Saved annotations are missing segments or the numbering sequence.')
            self.data = saved

    @property
    def pending(self):
        return self.data['pending']

    @property
    def segments(self):
        return self.data['segments']

    def save(self, **changes):
        updated = {**self.data, **changes}
        name = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.output.parent,
                                    prefix=f'.{self.output.name}.', delete=False) as handle:
                name = Path(handle.name)
                json.dump(updated, handle, indent=2, allow_nan=False)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(name, self.output)
        finally:
            if name is not None:
                name.unlink(missing_ok=True)
        self.data = updated

    def commit(self, cut, region):
        return self.save_section(region, cuts=[self.pending['cut'], cut], method='two_cuts')

    def undo_last_section(self):
        remaining = self.segments[:-1]
        next_id = int(remaining[-1]['id'][1:]) + 1 if remaining else 1
        self.save(segments=remaining, next_id=next_id)

    def commit_polygon(self):
        vertices = self.pending['vertices']
        if len(vertices) < 3:
            raise ValueError('Choose at least three vertices.')
        region = Polygon(vertices)
        if not region.is_valid or region.area < 0.05:
            raise ValueError('Draw a simple polygon with at least 0.05 m² of area.')
        if not self.surfaces[self.pending['surface']].covers(region):
            raise ValueError('Keep the entire polygon inside the selected surface.')
        return self.save_section(region, cuts=[], method='polygon', vertices=vertices)

    def save_section(self, region, **annotation):
        kind = self.pending['surface']
        for segment in self.segments:
            if shape(segment['geometry']).intersection(region).area > 1e-4:
                raise ValueError(f"This section overlaps {segment['id']}. Adjust the selection.")
        number = self.data['next_id']
        entry = {
            'id': f'L{number:03d}', 'surface': kind,
            **annotation, 'geometry': mapping(region),
            'area_m2': round(region.area, 3),
        }
        self.save(segments=[*self.segments, entry], next_id=number + 1, pending=None)
        return entry
