"""Sample a quintic Hermite segment with position, heading and curvature constraints."""

from itertools import product
import math

import numpy as np

from .prius_trajectory import SAMPLE_SPACING, TRACKING_CURVATURE


def endpoint_derivatives(pose, magnitude):
    _, _, yaw, curvature = pose
    tangent = np.array([math.cos(yaw), math.sin(yaw)])
    normal = np.array([-tangent[1], tangent[0]])
    return magnitude*tangent, magnitude**2*curvature*normal


def quintic_connector(start, goal, *, tangent_scales=(1., 1.)):
    """Return sampled [x, y, yaw, curvature] or None if the segment fails."""
    a, b = np.asarray(start[:2]), np.asarray(goal[:2])
    chord = np.linalg.norm(b-a)
    if chord < .05:
        return None
    va, aa = endpoint_derivatives(start, chord*tangent_scales[0])
    vb, ab = endpoint_derivatives(goal, chord*tangent_scales[1])

    # Endpoint derivatives of the equivalent degree-five Bézier polynomial.
    controls = np.array([
        a, a+va/5, a+2*va/5+aa/20, b-2*vb/5+ab/20, b-vb/5, b,
    ])
    velocities = 5*np.diff(controls, axis=0)
    accelerations = 4*np.diff(velocities, axis=0)
    # The velocity control polygon bounds the distance traversed per sample.
    max_speed = np.max(np.linalg.norm(velocities, axis=1))
    t = np.linspace(0, 1, max(12, math.ceil(max_speed/SAMPLE_SPACING)+1))

    def evaluate(points):
        degree = len(points)-1
        weights = np.column_stack([
            math.comb(degree, i)*t**i*(1-t)**(degree-i) for i in range(degree+1)
        ])
        return weights @ points

    xy = evaluate(controls)
    tangent = evaluate(velocities)
    second = evaluate(accelerations)
    norm = np.linalg.norm(tangent, axis=1)
    if np.min(norm) < .01:
        return None
    curvature = (tangent[:, 0]*second[:, 1]-tangent[:, 1]*second[:, 0])/norm**3
    if np.max(np.abs(curvature)) > TRACKING_CURVATURE:
        return None
    yaw = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    return np.column_stack((xy, yaw, curvature))


def quintic_candidates(start, goal):
    scales = (1., 1.15, 1.3, 1.45, 1.6, 1.75, .85)
    for scale in product(scales, repeat=2):
        curve = quintic_connector(start, goal, tangent_scales=scale)
        if curve is not None:
            yield curve
