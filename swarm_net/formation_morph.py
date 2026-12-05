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
