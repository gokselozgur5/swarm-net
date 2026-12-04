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


def find_nearest_neighbors(
    source: np.ndarray,
    target: np.ndarray,
    max_distance: float | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Find nearest target point for each source point."""
    diffs = source[:, None, :] - target[None, :, :]
    dists = np.linalg.norm(diffs, axis=2)
    indices = np.argmin(dists, axis=1)
    min_dists = dists[np.arange(len(source)), indices]
    if max_distance is not None:
        mask = min_dists <= max_distance
        return np.where(mask)[0], indices[mask], min_dists[mask]
    return np.arange(len(source)), indices, min_dists
