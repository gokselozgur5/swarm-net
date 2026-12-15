"""Multi-cell LiPo pack voltage imbalance and internal-resistance health guard."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Sequence


class CellHealthSeverity(str, Enum):
    HEALTHY = "healthy"
    WARNING = "warning"
    CRITICAL = "critical"


@dataclass(frozen=True)
class CellImbalanceConfig:
    warn_delta_v: float = 0.05
    crit_delta_v: float = 0.12
    warn_ir_drift_ratio: float = 0.25
    crit_ir_drift_ratio: float = 0.50


@dataclass(frozen=True)
class CellImbalanceReport:
    cell_count: int
    min_v: float
    max_v: float
    mean_v: float
    delta_v: float
    weakest_cell_idx: int
    max_ir_drift_ratio: float
    severity: CellHealthSeverity


def _validate_inputs(
    voltages_v: Sequence[float],
    ir_mohm: Optional[Sequence[float]],
    cfg: CellImbalanceConfig,
) -> None:
    if not voltages_v:
        raise ValueError("cell voltages must not be empty")
    if any(not math.isfinite(v) or v <= 0.0 for v in voltages_v):
        raise ValueError("cell voltages must be finite and positive")
    if (
        not math.isfinite(cfg.warn_delta_v)
        or not math.isfinite(cfg.crit_delta_v)
        or cfg.warn_delta_v <= 0.0
        or cfg.crit_delta_v < cfg.warn_delta_v
    ):
        raise ValueError("invalid voltage delta thresholds")
    if (
        not math.isfinite(cfg.warn_ir_drift_ratio)
        or not math.isfinite(cfg.crit_ir_drift_ratio)
        or cfg.warn_ir_drift_ratio <= 0.0
        or cfg.crit_ir_drift_ratio < cfg.warn_ir_drift_ratio
    ):
        raise ValueError("invalid IR drift thresholds")
    if ir_mohm is not None:
        if len(ir_mohm) != len(voltages_v):
            raise ValueError("IR sequence length must match cell voltage count")
        if any(not math.isfinite(r) or r <= 0.0 for r in ir_mohm):
            raise ValueError("IR values must be finite and positive")


def analyze_pack(
    voltages_v: Sequence[float],
    ir_mohm: Optional[Sequence[float]] = None,
    cfg: Optional[CellImbalanceConfig] = None,
) -> CellImbalanceReport:
    config = cfg or CellImbalanceConfig()
    _validate_inputs(voltages_v, ir_mohm, config)
    min_v = min(voltages_v)
    max_v = max(voltages_v)
    weakest_idx = voltages_v.index(min_v)
    delta_v = max_v - min_v
    mean_v = sum(voltages_v) / len(voltages_v)
    if min_v == max_v:
        mean_v = min_v
    if ir_mohm is not None:
        min_ir = min(ir_mohm)
        max_ir_drift_ratio = (max(ir_mohm) - min_ir) / min_ir
    else:
        max_ir_drift_ratio = 0.0
    if delta_v >= config.crit_delta_v or max_ir_drift_ratio >= config.crit_ir_drift_ratio:
        severity = CellHealthSeverity.CRITICAL
    elif delta_v >= config.warn_delta_v or max_ir_drift_ratio >= config.warn_ir_drift_ratio:
        severity = CellHealthSeverity.WARNING
    else:
        severity = CellHealthSeverity.HEALTHY
    return CellImbalanceReport(
        cell_count=len(voltages_v),
        min_v=min_v,
        max_v=max_v,
        mean_v=mean_v,
        delta_v=delta_v,
        weakest_cell_idx=weakest_idx,
        max_ir_drift_ratio=max_ir_drift_ratio,
        severity=severity,
    )
