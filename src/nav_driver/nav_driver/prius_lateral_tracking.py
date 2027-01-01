"""Rear-axle curvature feedforward and feedback for the simulated Prius."""

import math

import numpy as np

from .prius_trajectory import MAX_CURVATURE


TRACKING_METHODS = ('pure_pursuit', 'rear_feedforward')
# The Gazebo model origin is 1.45 m ahead of the rear-wheel joints.
REAR_OFFSET_M = 1.45


def body_headings(stations, center_heading, initial_heading=None):
    """Convert the center path tangent to the heading of the Prius body."""
    center_heading = np.unwrap(center_heading)
    rear_heading = np.empty_like(center_heading)
    rear_heading[0] = center_heading[0] if initial_heading is None else initial_heading
    # For a point L ahead of the rear axle, body yaw changes with center
    # arclength at sin(center tangent - body yaw) / L.
    for i, step in enumerate(np.diff(stations)):
        a, b = center_heading[i:i+2]
        yaw = rear_heading[i]
        mid = (a+b)/2
        initial_rate = math.sin(a-yaw)/REAR_OFFSET_M
        rear_heading[i+1] = yaw + step*math.sin(mid-yaw-initial_rate*step/2)/REAR_OFFSET_M
    return rear_heading


class RearFeedforward:
    def __init__(self, path, *, lateral_gain=.85, heading_gain=1.6, turn_clearance_gain=.30):
        self.stations = path[:, 0]
        self.lateral_gain = lateral_gain
        self.heading_gain = heading_gain
        # Bias the rear-axle target away from the inside of the bend to give the
        # angled body footprint room near an inside corner.
        self.outward_offset = np.clip(-turn_clearance_gain*path[:, 4], -.05, .05)
        center_heading = np.unwrap(path[:, 3])
        rear_heading = body_headings(self.stations, center_heading)
        self.rear_heading = rear_heading
        self.rear_x = path[:, 1] - REAR_OFFSET_M*np.cos(rear_heading)
        self.rear_y = path[:, 2] - REAR_OFFSET_M*np.sin(rear_heading)
        # Convert center arclength to rear arclength by cos(tangent - yaw).
        self.feedforward = np.tan(center_heading-rear_heading)/REAR_OFFSET_M

    def curvature(self, station, x, y, yaw):
        heading = np.interp(station, self.stations, self.rear_heading)
        ref_x = np.interp(station, self.stations, self.rear_x)
        ref_y = np.interp(station, self.stations, self.rear_y)
        feedforward = np.interp(station, self.stations, self.feedforward)
        dx = (x - REAR_OFFSET_M*math.cos(yaw)) - ref_x
        dy = (y - REAR_OFFSET_M*math.sin(yaw)) - ref_y
        offset = np.interp(station, self.stations, self.outward_offset)
        lateral_error = -dx*math.sin(heading) + dy*math.cos(heading) - offset
        heading_error = math.sin(yaw-heading)
        return float(np.clip(feedforward - self.lateral_gain*lateral_error
                             - self.heading_gain*heading_error, -MAX_CURVATURE, MAX_CURVATURE))
