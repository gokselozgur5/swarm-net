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
    if corridor_width is not None and corridor_width <= 0.0:
        raise ValueError("corridor_width must be positive")
    slots = generate_formation(kind, center, count, spacing=spacing, heading=heading)
    if corridor_width is None or len(slots) <= 1:
        return slots
    lat_x, lat_y = -math.sin(heading), math.cos(heading)
    lats = [(p.x - center.x) * lat_x + (p.y - center.y) * lat_y for p in slots]
    span = max(lats) - min(lats)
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


def assign_formation_roles(
    agents: Sequence[FormationAgent],
    target_slots: Sequence[Vec3],
) -> tuple[dict[str, Vec3], float, tuple[str, ...]]:
    """Assign active agents to target slots with minimum Euclidean cost."""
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
