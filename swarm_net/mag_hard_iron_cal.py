"""3-axis magnetometer hard-iron offset and axis-span scale calibrator."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class MagCalResult:
    """Calibration output: hard-iron offset, axis-scale factors, and sphericity."""

    offset: tuple[float, float, float]
    scale: tuple[float, float, float]
    sphericity: float


def calibrate_magnetometer(
    samples: Sequence[Sequence[float]], min_span: float = 1e-6
) -> MagCalResult:
    """Computes hard-iron offset, axis-span scale factors, and sphericity score."""
    if not math.isfinite(min_span) or min_span <= 0.0:
        raise ValueError("min_span must be finite and positive")
    if not samples:
        raise ValueError("samples must not be empty")
    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    for s in samples:
        if len(s) != 3:
            raise ValueError("each sample must have 3 axes")
        for i in range(3):
            v = float(s[i])
            if not math.isfinite(v):
                raise ValueError("sample contains non-finite value")
            mins[i] = min(mins[i], v)
            maxs[i] = max(maxs[i], v)
    half_spans = [0.5 * (maxs[i] - mins[i]) for i in range(3)]
    if any((maxs[i] - mins[i]) < min_span for i in range(3)):
        raise ValueError("degenerate axis span")
    offset = (0.5 * (maxs[0] + mins[0]), 0.5 * (maxs[1] + mins[1]), 0.5 * (maxs[2] + mins[2]))
    avg_hs = sum(half_spans) / 3.0
    if min(half_spans) == max(half_spans):
        avg_hs = min(half_spans)
    scale = (avg_hs / half_spans[0], avg_hs / half_spans[1], avg_hs / half_spans[2])
    sphericity = max(0.0, min(1.0, min(half_spans) / max(half_spans)))
    return MagCalResult(offset=offset, scale=scale, sphericity=sphericity)


def apply_mag_calibration(
    sample: Sequence[float], cal: MagCalResult
) -> tuple[float, float, float]:
    """Applies hard-iron offset removal and axis-scale correction to a sample."""
    return (
        (float(sample[0]) - cal.offset[0]) * cal.scale[0],
        (float(sample[1]) - cal.offset[1]) * cal.scale[1],
        (float(sample[2]) - cal.offset[2]) * cal.scale[2],
    )
