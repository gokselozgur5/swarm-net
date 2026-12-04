"""Deterministic mission DSL parser and validator."""

from dataclasses import dataclass, field
from typing import List, Tuple


class DslValidationError(ValueError):
    """Raised when mission DSL syntax or bounds validation fails."""


@dataclass(frozen=True)
class MissionDirective:
    """Single parsed mission command."""

    command: str
    args: Tuple[str, ...] = ()
    line_no: int = 0


@dataclass(frozen=True)
class MissionPlan:
    """Validated deterministic mission plan."""

    directives: List[MissionDirective] = field(default_factory=list)
    waypoints: List[Tuple[float, float, float]] = field(default_factory=list)
    formation: str = "line"
    speed_mps: float = 10.0
