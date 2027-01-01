"""Select trajectory endpoints from tangent circles at island junctions."""

from dataclasses import dataclass
import math

import numpy as np

from .prius_trajectory import TRACKING_CURVATURE, TrajectoryError


@dataclass(frozen=True)
class Fillet:
    entry_trim_m: float
    exit_trim_m: float
    radius_m: float
    center_xy_m: tuple
    corner_xy_m: tuple
    tangent_in_xy_m: tuple
    tangent_out_xy_m: tuple
    turn_rad: float


def tangent_fillet(entry_xy, exit_xy, entry_heading, exit_heading, *, radius_extra_m=0.0):
    """Place a guide circle with tangencies on the approach and departure sides."""
    turn = math.remainder(exit_heading - entry_heading, math.tau)
    if abs(turn) < math.radians(15) or abs(turn) > math.radians(165):
        return None

    incoming = np.array([math.cos(entry_heading), math.sin(entry_heading)])
    outgoing = np.array([math.cos(exit_heading), math.sin(exit_heading)])
    entry = np.asarray(entry_xy)
    exit_point = np.asarray(exit_xy)
    before, after = np.linalg.solve(np.column_stack((incoming, -outgoing)), exit_point-entry)
    corner = entry + before*incoming

    tangent_ratio = math.tan(abs(turn)/2)
    # Place the interpolation anchors inside each lane.
    gate_margin_m = .55
    radius = max(1/TRACKING_CURVATURE, (before+gate_margin_m)/tangent_ratio,
                 (-after+gate_margin_m)/tangent_ratio) + radius_extra_m
    tangent_distance = radius*tangent_ratio
    tangent_in = corner - tangent_distance*incoming
    tangent_out = corner + tangent_distance*outgoing
    normal = np.array([-incoming[1], incoming[0]]) * math.copysign(1., turn)
    center = tangent_in + radius*normal

    return Fillet(float(tangent_distance-before), float(tangent_distance+after), radius,
                  tuple(center), tuple(corner), tuple(tangent_in), tuple(tangent_out), turn)


def fillet_windows(axes, actions, radius_extra_m):
    """Return per-lane trims and the circular guides for turn transitions."""
    entry_trims = [0.0]*len(axes)
    exit_trims = [0.0]*len(axes)
    guides = {}
    for i, (entry, departure, action) in enumerate(zip(axes, axes[1:], actions)):
        start, end = entry.contacts[1], departure.contacts[0]
        heading_in, heading_out = entry.heading(entry.end), departure.heading(departure.start)
        angle = abs(math.remainder(heading_out-heading_in, math.tau))
        if action['action'] == 'u_turn' or angle > math.radians(165):
            raise TrajectoryError(f"{action['junction']}: circular turn anchors do not support a U-turn.", start)

        guide = tangent_fillet(start, end, heading_in, heading_out, radius_extra_m=radius_extra_m)
        if guide is None:
            # Near-parallel directions have no stable tangent-line intersection.
            reach = math.dist(start, end)/2
            exit_trims[i] = min(reach, (entry.end-entry.start)*.48)
            entry_trims[i+1] = min(reach, (departure.end-departure.start)*.48)
        else:
            exit_trims[i] = guide.entry_trim_m
            entry_trims[i+1] = guide.exit_trim_m
            guides[i] = guide
    return list(zip(entry_trims, exit_trims)), guides
