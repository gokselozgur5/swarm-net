"""LiPo battery discharge model, RTH threshold, and flight time estimator."""

from __future__ import annotations

import math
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
    if not math.isfinite(soc):
        raise ValueError("soc must be finite")
    if not math.isfinite(cfg.cell_full_v):
        raise ValueError("cell_full_v must be finite")
    if not math.isfinite(cfg.cell_nominal_v):
        raise ValueError("cell_nominal_v must be finite")
    clamped = max(0.0, min(1.0, soc))
    if clamped >= 0.2:
        t = (clamped - 0.2) / 0.8
        return cfg.cell_nominal_v + t * (cfg.cell_full_v - cfg.cell_nominal_v)
    if not math.isfinite(cfg.cell_empty_v):
        raise ValueError("cell_empty_v must be finite")
    t = clamped / 0.2
    return cfg.cell_empty_v + (t**1.5) * (cfg.cell_nominal_v - cfg.cell_empty_v)


class BatteryModel:
    """LiPo discharge simulator with RTH threshold and flight time estimation."""

    def __init__(self, config: BatteryConfig | None = None) -> None:
        self.config = config or BatteryConfig()
        full_v = self.config.cell_full_v * self.config.cells
        self.state = BatteryState(soc=1.0, consumed_mah=0.0, voltage_v=full_v, elapsed_s=0.0)

    def step(self, dt_s: float, current_a: float | None = None) -> BatteryState:
        """Advance discharge simulation by dt_s seconds at current_a amperes."""
        if not math.isfinite(dt_s):
            raise ValueError("dt_s must be finite")
        if current_a is not None and not math.isfinite(current_a):
            raise ValueError("current_a must be finite")
        if dt_s <= 0.0:
            return self.state
        if current_a is None and not math.isfinite(self.config.hover_current_a):
            raise ValueError("hover_current_a must be finite")
        if current_a is not None and current_a < 0.0:
            raise ValueError("current_a must be non-negative")
        draw_a = self.config.hover_current_a if current_a is None else max(0.0, current_a)
        delta_mah = draw_a * (dt_s / 3600.0) * 1000.0
        if not math.isfinite(self.config.capacity_mah):
            raise ValueError("capacity_mah must be finite")
        self.state.consumed_mah = min(self.config.capacity_mah, self.state.consumed_mah + delta_mah)
        self.state.soc = max(0.0, 1.0 - self.state.consumed_mah / self.config.capacity_mah)
        if not math.isfinite(self.config.cells):
            raise ValueError("cells must be finite")
        self.state.voltage_v = lipo_cell_voltage(self.state.soc, self.config) * self.config.cells
        self.state.elapsed_s += dt_s
        return self.state

    def remaining_flight_time_s(self, current_a: float | None = None) -> float:
        """Estimate remaining flight time in seconds above reserve_soc."""
        if current_a is not None and not math.isfinite(current_a):
            raise ValueError("current_a must be finite")
        if not math.isfinite(self.config.capacity_mah) or not math.isfinite(
            self.config.hover_current_a
        ):
            raise ValueError("capacity_mah and hover_current_a must be finite")
        if current_a is not None and current_a < 0.0:
            raise ValueError("current_a must be non-negative")
        draw_a = self.config.hover_current_a if current_a is None else current_a
        if draw_a <= 0.0:
            return float("inf")
        if not math.isfinite(self.config.reserve_soc):
            raise ValueError("reserve_soc must be finite")
        if self.state.soc < self.config.reserve_soc:
            raise ValueError("soc must be at least reserve_soc")
        usable_soc = max(0.0, self.state.soc - self.config.reserve_soc)
        usable_mah = usable_soc * self.config.capacity_mah
        return (usable_mah / 1000.0) / draw_a * 3600.0

    def should_rth(self, return_time_s: float = 0.0, current_a: float | None = None) -> bool:
        """Return True when battery reaches RTH threshold or lacks return margin."""
        if not math.isfinite(self.state.soc):
            raise ValueError("soc must be finite")
        if not math.isfinite(self.config.rth_soc_threshold):
            raise ValueError("rth_soc_threshold must be finite")
        if self.state.soc <= self.config.rth_soc_threshold:
            return True
        if not math.isfinite(return_time_s):
            raise ValueError("return_time_s must be finite")
        if return_time_s < 0.0:
            raise ValueError("return_time_s must be non-negative")
        if return_time_s > 0.0:
            return self.remaining_flight_time_s(current_a) <= return_time_s
        return False
