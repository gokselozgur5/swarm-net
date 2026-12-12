"""Dynamic formation morphing, role reassignment, and collision-free transitions."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .formation import generate_formation
from .hungarian import solve_assignment
from .models import Vec3


@dataclass(frozen=True)
class MorphConfig:
    """Configuration for formation morphing and collision-free transitions."""

    min_separation: float = 2.0
    max_corridor_width: float | None = None
    transition_steps: int = 5
    smoothing: str = "linear"


@dataclass(frozen=True)
class FormationAgent:
    """Snapshot of an agent participating in formation morphing."""

    agent_id: str
    position: Vec3
    active: bool = True


@dataclass(frozen=True)
class MorphPlan:
    """Output of formation morphing including role assignments and trajectories."""

    assignments: dict[str, Vec3]
    waypoints: dict[str, tuple[Vec3, ...]]
    total_cost: float
    max_displacement: float
    min_inter_agent_dist: float
    dropped_ids: tuple[str, ...]


def compute_corridor_slots(
    kind: str,
    center: Vec3,
    count: int,
    spacing: float = 5.0,
    heading: float = 0.0,
    corridor_width: float | None = None,
) -> list[Vec3]:
    """Generate formation slots laterally compressed to fit corridor_width if set."""
    if corridor_width is not None and (not math.isfinite(corridor_width) or corridor_width <= 0.0):
        raise ValueError("corridor_width must be finite and positive")
    slots = generate_formation(kind, center, count, spacing=spacing, heading=heading)
    if corridor_width is None or len(slots) <= 1:
        return slots
    lat_x, lat_y = -math.sin(heading), math.cos(heading)
    lats = [(p.x - center.x) * lat_x + (p.y - center.y) * lat_y for p in slots]
    span = max(lats) - min(lats)
    if corridor_width < span <= 1e-9:
        raise ValueError("lateral span must exceed 1e-9")
    if span <= corridor_width or span <= 1e-9:
        return slots
    scale = corridor_width / span
    return [
        Vec3(
            p.x + (lat * scale - lat) * lat_x,
            p.y + (lat * scale - lat) * lat_y,
            p.z,
        )
        for p, lat in zip(slots, lats)
    ]


def _validate_agents(agents: Sequence[FormationAgent]) -> None:
    """Validate that all agent IDs are unique and positions are finite."""
    seen: set[str] = set()
    for agent in agents:
        if agent.agent_id in seen:
            raise ValueError(f"duplicate agent_id: {agent.agent_id!r}")
        seen.add(agent.agent_id)
        pos = agent.position
        if not (math.isfinite(pos.x) and math.isfinite(pos.y) and math.isfinite(pos.z)):
            raise ValueError(f"agent position must be finite: {agent.agent_id!r}")


def assign_formation_roles(
    agents: Sequence[FormationAgent],
    target_slots: Sequence[Vec3],
) -> tuple[dict[str, Vec3], float, tuple[str, ...]]:
    """Assign active agents to target slots with minimum Euclidean cost."""
    _validate_agents(agents)
    active = [agent for agent in agents if agent.active]
    dropped = tuple(agent.agent_id for agent in agents if not agent.active)
    if not active:
        return {}, 0.0, dropped
    if len(target_slots) < len(active):
        raise ValueError("not enough target slots for active agents")
    cost_matrix = [
        [agent.position.distance_to(slot) for slot in target_slots]
        for agent in active
    ]
    result = solve_assignment(cost_matrix)
    assignments = {
        active[row].agent_id: target_slots[col]
        for row, col in result.assignments
    }
    return assignments, result.total_cost, dropped


def _ease_alpha(t: float, smoothing: str) -> float:
    """Map normalized progress t in [0, 1] using linear or smoothstep easing."""
    if smoothing == "linear":
        return t
    if smoothing == "smoothstep":
        return t * t * (3.0 - 2.0 * t)
    raise ValueError(f"Unknown smoothing mode: {smoothing!r}")


def _resolve_step_collisions(
    positions: dict[str, Vec3], min_sep: float
) -> tuple[dict[str, Vec3], float]:
    """Separate pairs closer than min_sep and return adjusted positions and min distance."""
    ids = sorted(positions)
    pos = dict(positions)
    if len(ids) < 2:
        return pos, math.inf
    for _ in range(3 if min_sep > 0.0 else 0):
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                a, b = ids[i], ids[j]
                pa, pb = pos[a], pos[b]
                dx, dy, dz = pb.x - pa.x, pb.y - pa.y, pb.z - pa.z
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                if dist < min_sep:
                    if 0.0 < dist <= 1e-9:
                        raise ValueError("pair separation must exceed 1e-9")
                    ux, uy, uz = (dx / dist, dy / dist, dz / dist) if dist > 1e-9 else (0.0, 1.0, 0.0)
                    push = 0.5 * (min_sep - dist) + 1e-6
                    pos[a] = Vec3(pa.x - ux * push, pa.y - uy * push, pa.z - uz * push)
                    pos[b] = Vec3(pb.x + ux * push, pb.y + uy * push, pb.z + uz * push)
    min_dist = min(
        pos[ids[i]].distance_to(pos[ids[j]])
        for i in range(len(ids))
        for j in range(i + 1, len(ids))
    )
    return pos, min_dist


def plan_transition_waypoints(
    starts: dict[str, Vec3],
    targets: dict[str, Vec3],
    steps: int = 5,
    min_separation: float = 2.0,
    smoothing: str = "linear",
) -> tuple[dict[str, tuple[Vec3, ...]], float]:
    """Generate collision-free linear or smoothstep transition waypoints."""
    if steps < 1:
        raise ValueError("steps must be >= 1")
    if not math.isfinite(min_separation) or min_separation < 0.0:
        raise ValueError("min_separation must be finite and non-negative")
    ids = sorted(targets)
    if not ids:
        return {}, math.inf
    trajectories: dict[str, list[Vec3]] = {aid: [] for aid in ids}
    min_dist = math.inf
    for step in range(1, steps + 1):
        alpha = _ease_alpha(step / steps, smoothing)
        raw = {
            aid: Vec3(
                starts[aid].x + alpha * (targets[aid].x - starts[aid].x),
                starts[aid].y + alpha * (targets[aid].y - starts[aid].y),
                starts[aid].z + alpha * (targets[aid].z - starts[aid].z),
            )
            for aid in ids
        }
        sep = min_separation if step < steps else 0.0
        resolved, step_min = _resolve_step_collisions(raw, sep)
        min_dist = min(min_dist, step_min)
        for aid in ids:
            trajectories[aid].append(resolved[aid])
    return {aid: tuple(pts) for aid, pts in trajectories.items()}, min_dist


def morph_formation(
    agents: Sequence[FormationAgent],
    kind: str,
    center: Vec3,
    spacing: float = 5.0,
    heading: float = 0.0,
    cfg: MorphConfig = MorphConfig(),
) -> MorphPlan:
    """Morph swarm into target formation with minimum-cost assignment and safe waypoints."""
    _validate_agents(agents)
    active = [agent for agent in agents if agent.active]
    slots = compute_corridor_slots(
        kind, center, len(active), spacing=spacing, heading=heading, corridor_width=cfg.max_corridor_width
    )
    assignments, total_cost, dropped = assign_formation_roles(agents, slots)
    starts = {agent.agent_id: agent.position for agent in active}
    waypoints, min_dist = plan_transition_waypoints(
        starts, assignments, steps=cfg.transition_steps, min_separation=cfg.min_separation, smoothing=cfg.smoothing
    )
    max_disp = max((starts[aid].distance_to(assignments[aid]) for aid in assignments), default=0.0)
    return MorphPlan(
        assignments=assignments,
        waypoints=waypoints,
        total_cost=total_cost,
        max_displacement=max_disp,
        min_inter_agent_dist=min_dist,
        dropped_ids=dropped,
    )
