"""3D multilateration acoustic ranging position solver."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class AnchorMeasurement3d:
    """3D anchor position and measured acoustic range."""

    position: Tuple[float, float, float]
    range_m: float


def solve_position_3d(
    anchors: Sequence[AnchorMeasurement3d],
    initial: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    max_iterations: int = 32,
    convergence_tol: float = 1e-6,
    damping: float = 1e-6,
) -> Tuple[float, float, float]:
    """Estimate 3D target position using damped Gauss-Newton multilateration."""
    if len(anchors) < 4:
        raise ValueError("at least 4 anchors are required for 3D ranging")
    if any(not math.isfinite(v) for v in initial):
        raise ValueError("initial guess must be finite")
    for a in anchors:
        if any(not math.isfinite(v) for v in a.position) or not math.isfinite(a.range_m) or a.range_m < 0.0:
            raise ValueError("anchor position and range must be finite and non-negative")
    if not math.isfinite(damping):
        raise ValueError("damping must be finite")

    pos = np.array(initial, dtype=float)
    for _ in range(max_iterations):
        h = np.eye(3) * damping
        g = np.zeros(3)
        for a in anchors:
            diff = pos - np.array(a.position, dtype=float)
            dist = max(float(np.linalg.norm(diff)), 1e-9)
            jac = diff / dist
            h += np.outer(jac, jac)
            g -= jac * (dist - a.range_m)
        step = np.linalg.solve(h, g)
        pos += step
        if float(np.linalg.norm(step)) < convergence_tol:
            break
    return (float(pos[0]), float(pos[1]), float(pos[2]))
