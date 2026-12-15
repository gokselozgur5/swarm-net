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
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError(f"dt must be a finite positive number, got {dt}")
    if not math.isfinite(min_sep) or min_sep < 0.0:
        raise ValueError(f"min_sep must be a finite non-negative number, got {min_sep}")
    if not trajectories:
        return []
    non_empty = [tr for tr in trajectories if tr.waypoints]
    if not non_empty:
        return []
    t_start = min(tr.waypoints[0].t for tr in non_empty)
    t_end = max(tr.waypoints[-1].t for tr in non_empty)
    conflicts: list[Conflict4D] = []
    span = t_end - t_start
    steps = math.floor(span / dt) if span > 0.0 else 0
    times = [min(t_start + k * dt, t_end) for k in range(steps + 1)]
    if not times or times[-1] < t_end:
        times.append(t_end)
    for t in times:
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
    return conflicts


def apply_speed_hold(
    traj: Trajectory4D,
    delay: float = 0.0,
    speed_scale: float = 1.0,
) -> Trajectory4D:
    """Return a new Trajectory4D shifted by delay and scaled in duration by 1/speed_scale."""
    if not math.isfinite(delay):
        raise ValueError(f"delay must be a finite number, got {delay}")
    if not math.isfinite(speed_scale) or speed_scale <= 0.0:
        raise ValueError(f"speed_scale must be a finite positive number, got {speed_scale}")
    if not traj.waypoints:
        return traj
    t0 = traj.waypoints[0].t
    inv_scale = 1.0 / speed_scale
    new_wps = tuple(
        Waypoint4D(
            x=w.x,
            y=w.y,
            z=w.z,
            t=t0 + delay + (w.t - t0) * inv_scale,
        )
        for w in traj.waypoints
    )
    return Trajectory4D(agent_id=traj.agent_id, waypoints=new_wps, priority=traj.priority)


def deconflict_trajectories(
    trajectories: list[Trajectory4D],
    min_sep: float = 5.0,
    dt: float = 0.5,
    max_delay: float = 30.0,
    delay_step: float = 1.0,
    speed_scales: tuple[float, ...] = (1.0, 0.85, 0.7, 1.15),
) -> DeconflictResult:
    """Resolve 4D conflicts by priority-ordered speed scaling and start-time holds."""
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError(f"dt must be a finite positive number, got {dt}")
    if not math.isfinite(min_sep) or min_sep < 0.0:
        raise ValueError(f"min_sep must be a finite non-negative number, got {min_sep}")
    if not math.isfinite(delay_step) or delay_step <= 0.0:
        raise ValueError(f"delay_step must be a finite positive number, got {delay_step}")
    if not math.isfinite(max_delay) or max_delay < 0.0:
        raise ValueError(f"max_delay must be a finite non-negative number, got {max_delay}")
    if not speed_scales:
        raise ValueError("speed_scales must not be empty")
    ordered = sorted(trajectories, key=lambda tr: (-tr.priority, tr.agent_id))
    accepted: list[Trajectory4D] = []
    shifts: dict[str, float] = {}
    scales: dict[str, float] = {}

    for traj in ordered:
        chosen = traj
        chosen_delay, chosen_scale = 0.0, 1.0
        solved = False
        for scale in speed_scales:
            delay = 0.0
            while delay <= max_delay + 1e-9:
                if max_delay < delay <= max_delay + 1e-9:
                    raise ValueError("delay must not pass the maximum")
                cand = apply_speed_hold(traj, delay=delay, speed_scale=scale)
                if not any(
                    detect_conflicts([other, cand], min_sep=min_sep, dt=dt)
                    for other in accepted
                ):
                    chosen, chosen_delay, chosen_scale = cand, delay, scale
                    solved = True
                    break
                delay += delay_step
            if solved:
                break
        accepted.append(chosen)
        shifts[traj.agent_id] = chosen_delay
        scales[traj.agent_id] = chosen_scale

    residual = tuple(detect_conflicts(accepted, min_sep=min_sep, dt=dt))
    return DeconflictResult(
        trajectories={tr.agent_id: tr for tr in accepted},
        time_shifts=shifts,
        speed_scales=scales,
        residual_conflicts=residual,
    )
