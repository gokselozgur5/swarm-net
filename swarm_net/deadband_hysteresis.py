"""Symmetric input deadband with continuous rescaling for RC and gimbal axes."""

from dataclasses import dataclass
import math
from typing import Iterable, List


@dataclass(frozen=True)
class DeadbandConfig:
    deadband: float
    max_output: float


class DeadbandHysteresis:
    def __init__(self, deadband: float, max_output: float = 1.0) -> None:
        if not math.isfinite(deadband) or deadband < 0.0 or deadband >= 1.0:
            raise ValueError(f"deadband must be in [0.0, 1.0), got {deadband}")
        if not math.isfinite(max_output) or max_output <= 0.0:
            raise ValueError(f"max_output must be finite and > 0.0, got {max_output}")
        self.config = DeadbandConfig(deadband=deadband, max_output=max_output)

    def apply(self, x: float) -> float:
        if not math.isfinite(x):
            raise ValueError(f"input must be finite, got {x}")
        clamped = max(-1.0, min(1.0, x))
        mag = abs(clamped)
        if mag <= self.config.deadband:
            return 0.0
        scaled = (mag - self.config.deadband) / (1.0 - self.config.deadband)
        sign = 1.0 if clamped > 0.0 else -1.0
        return sign * scaled * self.config.max_output

    def apply_batch(self, xs: Iterable[float]) -> List[float]:
        return [self.apply(x) for x in xs]
