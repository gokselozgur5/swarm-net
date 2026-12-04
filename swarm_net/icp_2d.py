"""2D Iterative Closest Point (ICP) scan matching."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class ICPConfig:
    """Configuration parameters for 2D ICP scan matching."""

    max_iterations: int = 50
    tolerance: float = 1e-6
    max_correspondence_distance: float | None = None


@dataclass(frozen=True)
class ICPResult:
    """Result of 2D ICP alignment."""

    rotation: np.ndarray
    translation: np.ndarray
    iterations: int
    converged: bool
    rmse: float
