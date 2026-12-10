"""Speed that covers the remaining distance in one step, capped."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PaceInput:
    remaining_m: float
    dt_s: float
    max_speed_mps: float


def validate_pace(inp: PaceInput) -> None:
    """Rejects a bad remaining distance, time step, or speed cap."""
    if not math.isfinite(inp.remaining_m) or inp.remaining_m < 0.0:
        raise ValueError("remaining_m must be finite and >= 0")
    if not math.isfinite(inp.dt_s) or inp.dt_s <= 0.0:
        raise ValueError("dt_s must be finite and > 0")
    if not math.isfinite(inp.max_speed_mps) or inp.max_speed_mps <= 0.0:
        raise ValueError("max_speed_mps must be finite and > 0")


def patrol_pace(inp: PaceInput) -> float:
    """Returns zero when nothing remains. Otherwise the capped speed for this step."""
    validate_pace(inp)
    if inp.remaining_m == 0.0:
        return 0.0
    return min(inp.remaining_m / inp.dt_s, inp.max_speed_mps)
