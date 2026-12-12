"""Multi-cell LiPo pack voltage imbalance detector and passive bleed balancer."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence


@dataclass(frozen=True)
class BalancerConfig:
    imbalance_threshold_v: float = 0.030
    min_balance_voltage_v: float = 3.80
    critical_delta_v: float = 0.100


class BalanceStatus(str, Enum):
    BALANCED = "balanced"
    BALANCING = "balancing"
    CRITICAL_IMBALANCE = "critical_imbalance"


@dataclass(frozen=True)
class BalanceReport:
    min_v: float
    max_v: float
    delta_v: float
    status: BalanceStatus
    bleed_mask: list[bool]


def validate_voltages(voltages: Sequence[float]) -> None:
    if not voltages:
        raise ValueError("pack voltages must not be empty")
    for idx, v in enumerate(voltages):
        if not math.isfinite(v) or v <= 0.0:
            raise ValueError(f"invalid cell voltage at index {idx}: {v}")


def evaluate_pack_balance(
    voltages: Sequence[float],
    config: BalancerConfig = BalancerConfig(),
) -> BalanceReport:
    validate_voltages(voltages)
    min_v = min(voltages)
    max_v = max(voltages)
    delta_v = max_v - min_v
    if not math.isfinite(config.critical_delta_v):
        raise ValueError("critical_delta_v must be finite")
    if config.critical_delta_v <= 0.0:
        raise ValueError("critical_delta_v must be positive")
    if not math.isfinite(config.imbalance_threshold_v):
        raise ValueError("imbalance_threshold_v must be finite")
    if config.imbalance_threshold_v <= 0.0:
        raise ValueError("imbalance_threshold_v must be positive")
    if not math.isfinite(config.min_balance_voltage_v):
        raise ValueError("min_balance_voltage_v must be finite")
    if config.min_balance_voltage_v <= 0.0:
        raise ValueError("min_balance_voltage_v must be positive")

    if delta_v >= config.critical_delta_v:
        status = BalanceStatus.CRITICAL_IMBALANCE
    elif delta_v > config.imbalance_threshold_v and max_v >= config.min_balance_voltage_v:
        status = BalanceStatus.BALANCING
    else:
        status = BalanceStatus.BALANCED

    if status == BalanceStatus.BALANCED:
        bleed_mask = [False] * len(voltages)
    else:
        bleed_mask = [
            (v - min_v > config.imbalance_threshold_v) and (v >= config.min_balance_voltage_v)
            for v in voltages
        ]

    return BalanceReport(min_v=min_v, max_v=max_v, delta_v=delta_v, status=status, bleed_mask=bleed_mask)
