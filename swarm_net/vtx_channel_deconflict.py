"""5.8 GHz FPV VTX channel deconfliction with IMD3 avoidance."""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class VtxDeconflictConfig:
    """Configuration for 5.8 GHz VTX channel deconfliction."""

    min_spacing_mhz: float = 35.0
    imd3_guard_mhz: float = 20.0


def _validate_inputs(candidates_mhz: Sequence[float], config: VtxDeconflictConfig) -> None:
    if not candidates_mhz:
        raise ValueError("Candidate channel band must not be empty")
    if (
        not math.isfinite(config.min_spacing_mhz)
        or config.min_spacing_mhz <= 0.0
        or not math.isfinite(config.imd3_guard_mhz)
        or config.imd3_guard_mhz <= 0.0
    ):
        raise ValueError("Spacing and IMD3 guard must be positive finite values")
    if any(not math.isfinite(f) or f <= 0.0 for f in candidates_mhz):
        raise ValueError("Candidate frequencies must be positive finite values")


def is_channel_conflict_free(
    candidate_mhz: float, assigned: Sequence[float], config: VtxDeconflictConfig
) -> bool:
    """Return True if candidate_mhz satisfies spacing and IMD3 guards."""
    if not math.isfinite(candidate_mhz) or any(not math.isfinite(f) for f in assigned):
        return False
    if any(abs(candidate_mhz - f) < config.min_spacing_mhz for f in assigned):
        return False
    for i, f1 in enumerate(assigned):
        for f2 in assigned[i + 1 :]:
            if (
                abs(candidate_mhz - (2.0 * f1 - f2)) < config.imd3_guard_mhz
                or abs(candidate_mhz - (2.0 * f2 - f1)) < config.imd3_guard_mhz
            ):
                return False
    return True


def allocate_vtx_channels(
    candidates_mhz: Sequence[float],
    uav_count: int,
    config: VtxDeconflictConfig = VtxDeconflictConfig(),
) -> list[float]:
    """Greedily allocate uav_count conflict-free 5.8 GHz VTX channels."""
    _validate_inputs(candidates_mhz, config)
    assigned: list[float] = []
    for freq in sorted(candidates_mhz):
        if len(assigned) == uav_count:
            break
        if is_channel_conflict_free(freq, assigned, config):
            assigned.append(freq)
    if len(assigned) < uav_count:
        raise ValueError(f"Insufficient channels: requested {uav_count}, available {len(assigned)}")
    return assigned
