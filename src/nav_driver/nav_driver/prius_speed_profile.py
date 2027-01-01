"""Assign a longitudinal speed profile to a validated Prius trajectory."""

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import numpy as np


METHOD = 'curvature_envelope'


@dataclass(frozen=True)
class SpeedLimits:
    max_speed_mps: float = 1.0
    lateral_accel_mps2: float = .075
    accel_mps2: float = .45
    decel_mps2: float = .35

    def __post_init__(self):
        if any(not math.isfinite(value) or value <= 0 for value in asdict(self).values()):
            raise ValueError('All speed limits must be finite and positive.')


def speed_envelope(stations, curvature, limits):
    """Compute v(s) from the curvature, start/stop, and longitudinal bounds."""
    stations = np.asarray(stations, dtype=float)
    curvature = np.asarray(curvature, dtype=float)
    if (stations.ndim != 1 or len(stations) < 3 or curvature.shape != stations.shape
            or not np.isfinite(stations).all() or not np.isfinite(curvature).all()):
        raise ValueError('Speed planning requires finite, increasing stations and matching curvatures.')
    ds = np.diff(stations)
    if np.any(ds <= 0):
        raise ValueError('Speed planning requires strictly increasing stations.')

    cruise_squared = limits.max_speed_mps**2
    speed_squared = limits.lateral_accel_mps2 / np.maximum(
        np.abs(curvature), limits.lateral_accel_mps2/cruise_squared,
    )
    speed_squared[0] = speed_squared[-1] = 0.
    for i, step in enumerate(ds, 1):
        speed_squared[i] = min(speed_squared[i], speed_squared[i-1] + 2*limits.accel_mps2*step)
    for i in range(len(ds)-1, -1, -1):
        speed_squared[i] = min(speed_squared[i], speed_squared[i+1] + 2*limits.decel_mps2*ds[i])
    return np.sqrt(speed_squared)


def retime_route(route, limits):
    """Replace only the speed column, preserving validated geometry and spawn."""
    path = np.array(route.get('trajectory', []), dtype=float)
    if (route.get('vehicle') != 'prius' or path.ndim != 2 or path.shape[1] != 6
            or not np.isfinite(path).all()):
        raise ValueError('Expected a Prius trajectory with finite [s, x, y, yaw, curvature, speed] rows.')
    path[:, 5] = speed_envelope(path[:, 0], path[:, 4], limits)
    return dict(route, trajectory=path.tolist(), speed_profile={'method': METHOD, **asdict(limits)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    defaults = SpeedLimits()
    parser.add_argument('trajectory', type=Path, help='Validated Prius trajectory JSON')
    parser.add_argument('--output', type=Path, required=True, help='Output trajectory with updated speeds')
    parser.add_argument('--max-speed', type=float, default=defaults.max_speed_mps, help='Cruise limit (m/s)')
    parser.add_argument('--lateral-accel', type=float, default=defaults.lateral_accel_mps2,
                        help='Lateral acceleration limit (m/s²)')
    parser.add_argument('--accel', type=float, default=defaults.accel_mps2, help='Acceleration limit (m/s²)')
    parser.add_argument('--decel', type=float, default=defaults.decel_mps2, help='Deceleration limit (m/s²)')
    args = parser.parse_args()
    try:
        route = json.loads(args.trajectory.read_text(encoding='utf-8'))
        result = retime_route(route, SpeedLimits(args.max_speed, args.lateral_accel, args.accel, args.decel))
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n',
                               encoding='utf-8')
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    print(f'Updated Prius reference speed → {args.output}')


if __name__ == '__main__':
    main()
