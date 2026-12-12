"""Astrom-Hagglund relay-feedback PID autotuner."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable, Tuple


class TuningRule(str, Enum):
    ZIEGLER_NICHOLS = "ziegler_nichols"
    TYREUS_LUYBEN = "tyreus_luyben"


@dataclass(frozen=True)
class RelayConfig:
    relay_amplitude: float
    hysteresis: float = 0.0
    min_cycles: int = 3
    rule: TuningRule = TuningRule.ZIEGLER_NICHOLS

    def validate(self) -> None:
        if not math.isfinite(self.min_cycles):
            raise ValueError("invalid relay autotuner configuration")
        if (
            not math.isfinite(self.relay_amplitude)
            or self.relay_amplitude <= 0.0
            or not math.isfinite(self.hysteresis)
            or self.hysteresis < 0.0
            or self.min_cycles <= 0
        ):
            raise ValueError("invalid relay autotuner configuration")


@dataclass(frozen=True)
class PidGains:
    kp: float
    ki: float
    kd: float
    ku: float
    tu: float


def synthesize_gains(ku: float, tu: float, rule: TuningRule) -> PidGains:
    if not math.isfinite(ku) or not math.isfinite(tu):
        raise ValueError("non-finite ultimate gain or period")
    if rule == TuningRule.ZIEGLER_NICHOLS:
        return PidGains(0.6 * ku, 1.2 * ku / tu, 0.075 * ku * tu, ku, tu)
    kp = ku / 2.2
    return PidGains(kp, kp / (2.2 * tu), kp * (tu / 6.3), ku, tu)


def autotune_relay(samples: Iterable[Tuple[float, float]], cfg: RelayConfig) -> PidGains:
    cfg.validate()
    high, crossings = False, []
    min_y, max_y = math.inf, -math.inf
    for t, y in samples:
        if not (math.isfinite(t) and math.isfinite(y)):
            raise ValueError("non-finite sample")
        min_y, max_y = min(min_y, y), max(max_y, y)
        if not high and y > cfg.hysteresis:
            high = True
            crossings.append(t)
        elif high and y < -cfg.hysteresis:
            high = False
    if len(crossings) < cfg.min_cycles + 1:
        raise ValueError("insufficient oscillation cycles")
    amp = 0.5 * (max_y - min_y)
    if amp <= 0.0:
        raise ValueError("zero oscillation amplitude")
    tu = (crossings[-1] - crossings[0]) / (len(crossings) - 1)
    ku = (4.0 * cfg.relay_amplitude) / (math.pi * amp)
    return synthesize_gains(ku, tu, cfg.rule)
