"""Ramer-Douglas-Peucker 2D/3D waypoint polyline simplifier."""

from __future__ import annotations

from dataclasses import dataclass
import math
import sys
from typing import Sequence


@dataclass(frozen=True)
class RdpWaypoint:
    """A 3D waypoint coordinate in meters (use z=0.0 for 2D paths)."""

    x: float
    y: float
    z: float = 0.0


def _validate_inputs(waypoints: Sequence[RdpWaypoint], epsilon: float) -> None:
    if not math.isfinite(epsilon):
        raise ValueError("epsilon must be finite")
    if epsilon < 0.0:
        raise ValueError("epsilon must be non-negative")
    for idx, wp in enumerate(waypoints):
        if not (math.isfinite(wp.x) and math.isfinite(wp.y) and math.isfinite(wp.z)):
            raise ValueError(f"waypoint {idx} is non-finite")


def point_to_segment_distance_3d(
    point: RdpWaypoint,
    start: RdpWaypoint,
    end: RdpWaypoint,
) -> float:
    """Compute Euclidean distance from point to the 3D segment [start, end]."""
    abx, aby, abz = end.x - start.x, end.y - start.y, end.z - start.z
    len_sq = abx * abx + aby * aby + abz * abz
    if len_sq <= sys.float_info.epsilon:
        return math.dist((point.x, point.y, point.z), (start.x, start.y, start.z))
    apx, apy, apz = point.x - start.x, point.y - start.y, point.z - start.z
    t = max(0.0, min(1.0, (apx * abx + apy * aby + apz * abz) / len_sq))
    proj = (start.x + t * abx, start.y + t * aby, start.z + t * abz)
    return math.dist((point.x, point.y, point.z), proj)


def simplify_rdp_3d(
    waypoints: Sequence[RdpWaypoint],
    epsilon: float,
) -> list[RdpWaypoint]:
    """Simplify a 2D/3D waypoint polyline using iterative Ramer-Douglas-Peucker."""
    _validate_inputs(waypoints, epsilon)
    if len(waypoints) <= 2:
        return list(waypoints)
    keep = [False] * len(waypoints)
    keep[0] = True
    keep[-1] = True
    stack = [(0, len(waypoints) - 1)]
    while stack:
        start, end = stack.pop()
        if end <= start + 1:
            continue
        max_dist, max_idx = 0.0, start
        for idx in range(start + 1, end):
            dist = point_to_segment_distance_3d(waypoints[idx], waypoints[start], waypoints[end])
            if dist > max_dist:
                max_dist = dist
                max_idx = idx
        if max_dist > epsilon and max_idx > start:
            keep[max_idx] = True
            stack.append((start, max_idx))
            stack.append((max_idx, end))
    return [wp for idx, wp in enumerate(waypoints) if keep[idx]]
