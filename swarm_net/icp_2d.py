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


def best_fit_transform(
    source: np.ndarray,
    target: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute optimal 2D rigid rotation and translation via SVD."""
    src_mean = np.mean(source, axis=0)
    tgt_mean = np.mean(target, axis=0)
    src_centered = source - src_mean
    tgt_centered = target - tgt_mean
    cov = src_centered.T @ tgt_centered
    u_mat, _, vt_mat = np.linalg.svd(cov)
    rot = vt_mat.T @ u_mat.T
    if np.linalg.det(rot) < 0:
        vt_mat[-1, :] *= -1
        rot = vt_mat.T @ u_mat.T
    trans = tgt_mean - rot @ src_mean
    return rot, trans


def icp_2d(
    source: np.ndarray,
    target: np.ndarray,
    config: ICPConfig | None = None,
) -> ICPResult:
    """Align 2D source points to target points using ICP."""
    cfg = config or ICPConfig()
    if len(source) == 0 or len(target) == 0:
        raise ValueError("Source and target point clouds must be non-empty")
    if not (np.all(np.isfinite(source)) and np.all(np.isfinite(target))):
        raise ValueError("Source and target point clouds must contain only finite values")
    current = np.array(source, dtype=float, copy=True)
    total_rot = np.eye(2)
    total_trans = np.zeros(2)
    prev_rmse = float("inf")
    converged = False
    iters = 0
    for iters in range(1, cfg.max_iterations + 1):
        src_idx, tgt_idx, dists = find_nearest_neighbors(
            current, target, cfg.max_correspondence_distance
        )
        if len(src_idx) == 0:
            break
        rot, trans = best_fit_transform(current[src_idx], target[tgt_idx])
        current = (rot @ current.T).T + trans
        total_rot = rot @ total_rot
        total_trans = rot @ total_trans + trans
        rmse = float(np.sqrt(np.mean(dists**2)))
        if abs(prev_rmse - rmse) < cfg.tolerance:
            converged = True
            prev_rmse = rmse
            break
        prev_rmse = rmse
    return ICPResult(
        rotation=total_rot,
        translation=total_trans,
        iterations=iters,
        converged=converged,
        rmse=prev_rmse,
    )
