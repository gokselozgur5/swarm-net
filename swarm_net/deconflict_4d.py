"""4D space-time trajectory deconfliction and speed-hold solver."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Waypoint4D:
    """A 4D space-time waypoint (x, y, z, t)."""

    x: float
    y: float
    z: float
    t: float


@dataclass(frozen=True)
class Trajectory4D:
    """Piecewise-linear 4D trajectory for a single agent."""

    agent_id: str
    waypoints: tuple[Waypoint4D, ...]
    priority: int = 0


@dataclass(frozen=True)
class Conflict4D:
    """Pairwise 4D separation violation between two agents."""

    agent_a: str
    agent_b: str
    t: float
    distance: float


@dataclass(frozen=True)
class DeconflictResult:
    """Resolved trajectories and residual conflicts."""

    trajectories: dict[str, Trajectory4D]
    time_shifts: dict[str, float]
    speed_scales: dict[str, float]
    residual_conflicts: tuple[Conflict4D, ...]


def interpolate_position(traj: Trajectory4D, t: float) -> tuple[float, float, float] | None:
    """Return interpolated (x, y, z) at time t, or None if outside trajectory span."""
    wps = traj.waypoints
    if not wps or t < wps[0].t or t > wps[-1].t:
        return None
    for i in range(len(wps) - 1):
        w0, w1 = wps[i], wps[i + 1]
        if w0.t <= t <= w1.t:
            dt = w1.t - w0.t
            alpha = 0.0 if dt <= 0.0 else (t - w0.t) / dt
            return (
                w0.x + alpha * (w1.x - w0.x),
                w0.y + alpha * (w1.y - w0.y),
                w0.z + alpha * (w1.z - w0.z),
            )
    return (wps[-1].x, wps[-1].y, wps[-1].z)


def detect_conflicts(
    trajectories: list[Trajectory4D],
    min_sep: float = 5.0,
    dt: float = 0.5,
) -> list[Conflict4D]:
    """Sample all trajectory pairs at dt steps and return 4D separation violations."""
    if not trajectories:
        return []
    t_start = min(tr.waypoints[0].t for tr in trajectories if tr.waypoints)
    t_end = max(tr.waypoints[-1].t for tr in trajectories if tr.waypoints)
    conflicts: list[Conflict4D] = []
    t = t_start
    while t <= t_end + 1e-9:
        for i in range(len(trajectories)):
            p_a = interpolate_position(trajectories[i], t)
            if p_a is None:
                continue
            for j in range(i + 1, len(trajectories)):
                p_b = interpolate_position(trajectories[j], t)
                if p_b is None:
                    continue
                dist = math.dist(p_a, p_b)
                if dist < min_sep:
                    conflicts.append(
                        Conflict4D(
                            agent_a=trajectories[i].agent_id,
                            agent_b=trajectories[j].agent_id,
                            t=round(t, 6),
                            distance=dist,
                        )
                    )
        t += dt
    return conflicts
