"""High-C burst discharge LiPo voltage sag predictor and throttle ceiling limiter."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SagConfig:
    """Configuration for LiPo pack voltage sag prediction."""

    cell_count: int = 6
    min_cell_v: float = 3.3
    internal_resistance_ohm: float = 0.025
    max_burst_current_a: float = 80.0
    sag_gain: float = 1.0


@dataclass(frozen=True)
class SagPrediction:
    """Predicted loaded terminal voltage and safe throttle ceiling."""

    predicted_voltage_v: float
    voltage_drop_v: float
    safe_throttle_cap: float
    brownout_risk: bool


def _validate_config(cfg: SagConfig) -> None:
    vals = (
        cfg.cell_count,
        cfg.min_cell_v,
        cfg.internal_resistance_ohm,
        cfg.max_burst_current_a,
        cfg.sag_gain,
    )
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("configuration values must be finite")
    if (
        cfg.cell_count <= 0
        or cfg.min_cell_v <= 0.0
        or cfg.internal_resistance_ohm < 0.0
        or cfg.max_burst_current_a <= 0.0
        or cfg.sag_gain < 0.0
    ):
        raise ValueError("invalid sag configuration")


def predict_sag(
    resting_voltage_v: float,
    burst_current_a: float,
    cfg: SagConfig | None = None,
) -> SagPrediction:
    """Predict loaded terminal voltage under burst current and compute safe throttle cap."""
    config = cfg if cfg is not None else SagConfig()
    _validate_config(config)
    if not math.isfinite(resting_voltage_v) or not math.isfinite(burst_current_a):
        raise ValueError("inputs must be finite")
    if resting_voltage_v < 0.0 or burst_current_a < 0.0:
        raise ValueError("inputs must be non-negative")
    min_pack_v = config.min_cell_v * config.cell_count
    if resting_voltage_v < min_pack_v:
        raise ValueError("resting voltage must be at least the pack minimum")
    effective_r = config.internal_resistance_ohm * config.sag_gain
    voltage_drop_v = min(burst_current_a * effective_r, resting_voltage_v)
    predicted_voltage_v = max(resting_voltage_v - voltage_drop_v, 0.0)
    headroom_v = max(resting_voltage_v - min_pack_v, 0.0)
    max_safe_current = headroom_v / effective_r if effective_r > 0.0 else config.max_burst_current_a
    cap = 0.0 if headroom_v <= 0.0 else max(0.0, min(1.0, max_safe_current / config.max_burst_current_a))
    return SagPrediction(
        predicted_voltage_v=predicted_voltage_v,
        voltage_drop_v=voltage_drop_v,
        safe_throttle_cap=cap,
        brownout_risk=predicted_voltage_v < min_pack_v,
    )
