"""Deterministic mission DSL parser and validator.

Implements the Python swarm-planning grammar (spec #286), which is distinct from
the Rust flight-plan grammar in `crates/swarm-core/src/mission_dsl.rs` (spec #288).
See `docs/MISSION_DSL.md` for the full grammar comparison.
"""

from dataclasses import dataclass, field
import math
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


VALID_FORMATIONS = {"line", "wedge", "diamond", "circle"}
VALID_COMMANDS = {"WAYPOINT", "FORMATION", "SPEED", "HOLD", "RTL"}


def _parse_finite_float(token: str, line_no: int, label: str) -> float:
    """Parse a finite float token or raise DslValidationError with line context."""
    try:
        value = float(token)
    except ValueError as exc:
        raise DslValidationError(f"Line {line_no}: invalid {label} '{token}'") from exc
    if not math.isfinite(value):
        raise DslValidationError(f"Line {line_no}: non-finite {label} '{token}'")
    return value


def parse_mission_dsl(source: str) -> MissionPlan:
    """Parse and validate deterministic mission DSL text into a MissionPlan."""
    directives: List[MissionDirective] = []
    waypoints: List[Tuple[float, float, float]] = []
    formation = "line"
    speed_mps = 10.0

    for line_no, raw in enumerate(source.splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].upper()
        args = tuple(parts[1:])
        if cmd not in VALID_COMMANDS:
            raise DslValidationError(f"Line {line_no}: unknown command '{cmd}'")
        if cmd == "WAYPOINT":
            if len(args) != 3:
                raise DslValidationError(f"Line {line_no}: WAYPOINT requires 3 args (x y z)")
            x, y, z = (_parse_finite_float(a, line_no, name) for a, name in zip(args, ("x", "y", "z")))
            if not (0.0 <= z <= 500.0):
                raise DslValidationError(f"Line {line_no}: altitude {z} out of bounds [0, 500]")
            waypoints.append((x, y, z))
        elif cmd == "FORMATION":
            if len(args) != 1 or args[0].lower() not in VALID_FORMATIONS:
                raise DslValidationError(f"Line {line_no}: invalid formation '{args}'")
            formation = args[0].lower()
        elif cmd == "SPEED":
            if len(args) != 1:
                raise DslValidationError(f"Line {line_no}: SPEED requires 1 arg")
            speed_mps = _parse_finite_float(args[0], line_no, "speed")
            if not (0.5 <= speed_mps <= 50.0):
                raise DslValidationError(f"Line {line_no}: speed {speed_mps} out of bounds [0.5, 50.0]")
        elif cmd == "HOLD":
            if len(args) != 1:
                raise DslValidationError(f"Line {line_no}: HOLD requires 1 arg")
            hold_s = _parse_finite_float(args[0], line_no, "hold duration")
            if hold_s < 0.0:
                raise DslValidationError(f"Line {line_no}: HOLD requires non-negative seconds")
        elif cmd == "RTL":
            if args:
                raise DslValidationError(f"Line {line_no}: RTL takes no arguments")
        directives.append(MissionDirective(command=cmd, args=args, line_no=line_no))

    if not directives:
        raise DslValidationError("Mission DSL contains no directives")
    return MissionPlan(directives=directives, waypoints=waypoints, formation=formation, speed_mps=speed_mps)
