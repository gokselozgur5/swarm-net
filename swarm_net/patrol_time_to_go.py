"""Seconds required to cover the remaining patrol distance at the current ground speed."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TimeToGoInput:
    """Remaining path length and the ground speed available to cover it."""

    remaining_m: float
    speed_mps: float


def validate_time_to_go(inp: TimeToGoInput) -> None:
    """Rejects non-finite values and a negative distance or speed."""

    if not math.isfinite(inp.remaining_m) or inp.remaining_m < 0.0:
        raise ValueError("remaining_m must be finite and >= 0")
    if not math.isfinite(inp.speed_mps) or inp.speed_mps < 0.0:
        raise ValueError("speed_mps must be finite and >= 0")


def patrol_time_to_go(inp: TimeToGoInput) -> float:
    """Returns seconds to cover remaining_m at speed_mps."""

    validate_time_to_go(inp)
    if inp.remaining_m == 0.0:
        return 0.0
    if inp.speed_mps == 0.0:
        raise ValueError("speed_mps must be > 0 when remaining_m > 0")
    return inp.remaining_m / inp.speed_mps
