"""Geometry shared by the island route view and trajectory builder."""

from shapely import get_parts


def lane_gate(features, area, role, stream):
    props, _ = features[area]
    approach = next(a for a in props['approaches'] if stream in a[role])
    gate = features[approach['gate']][1]
    surface = features[stream['id']][1]
    parts = get_parts(gate.intersection(surface.buffer(.004)))
    cut = max((part for part in parts if part.length > .01),
              key=lambda part: part.length, default=gate)
    return tuple(cut.interpolate(.5, normalized=True).coords[0])
