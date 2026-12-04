"""LiPo battery discharge model, RTH threshold, and flight time estimator."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BatteryConfig:
    """Configuration parameters for a LiPo battery pack."""

    capacity_mah: float = 5200.0
    cells: int = 4
    hover_current_a: float = 18.0
    rth_soc_threshold: float = 0.25
    reserve_soc: float = 0.10
    cell_full_v: float = 4.20
    cell_nominal_v: float = 3.70
    cell_empty_v: float = 3.30


@dataclass
class BatteryState:
    """Mutable state of a simulated LiPo battery."""

    soc: float = 1.0
    consumed_mah: float = 0.0
    voltage_v: float = 16.8
    elapsed_s: float = 0.0


def lipo_cell_voltage(soc: float, cfg: BatteryConfig) -> float:
    """Compute single-cell LiPo voltage from state of charge in [0, 1]."""
    clamped = max(0.0, min(1.0, soc))
    if clamped >= 0.2:
        t = (clamped - 0.2) / 0.8
        return cfg.cell_nominal_v + t * (cfg.cell_full_v - cfg.cell_nominal_v)
    t = clamped / 0.2
    return cfg.cell_empty_v + (t**1.5) * (cfg.cell_nominal_v - cfg.cell_empty_v)
