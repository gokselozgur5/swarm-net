"""Dual-threshold hysteretic Schmitt trigger with rise/fall debounce dwell timers."""

from dataclasses import dataclass
from enum import Enum
import math


class TriggerEdge(Enum):
    """Edge transition event emitted by SchmittTriggerLatch.update."""

    NONE = "none"
    RISING = "rising"
    FALLING = "falling"


@dataclass(frozen=True)
class SchmittConfig:
    """Validated configuration for a hysteretic Schmitt trigger."""

    low_threshold: float
    high_threshold: float
    rise_dwell_s: float = 0.0
    fall_dwell_s: float = 0.0

    def __post_init__(self) -> None:
        if not (math.isfinite(self.low_threshold) and math.isfinite(self.high_threshold)):
            raise ValueError("thresholds must be finite")
        if self.low_threshold >= self.high_threshold:
            raise ValueError("low_threshold must be strictly less than high_threshold")
        if not (math.isfinite(self.rise_dwell_s) and math.isfinite(self.fall_dwell_s)):
            raise ValueError("dwell times must be finite")
        if self.rise_dwell_s < 0.0 or self.fall_dwell_s < 0.0:
            raise ValueError("dwell times must be non-negative")


class SchmittTriggerLatch:
    """Hysteretic Schmitt trigger with configurable rise and fall dwell timers."""

    def __init__(self, config: SchmittConfig, initial_state: bool = False) -> None:
        self._config = config
        self._state = bool(initial_state)
        self._dwell_elapsed_s = 0.0

    @property
    def state(self) -> bool:
        """Return the current latched boolean state."""
        return self._state

    def reset(self, state: bool = False) -> None:
        """Reset the latched state and clear any pending dwell timer."""
        self._state = bool(state)
        self._dwell_elapsed_s = 0.0

    def update(self, value: float, dt_s: float) -> TriggerEdge:
        """Update the trigger with a new sample and time delta."""
        if not (math.isfinite(value) and math.isfinite(dt_s)) or dt_s < 0.0:
            raise ValueError("value and dt_s must be finite, and dt_s must be non-negative")
        if not self._state:
            if value >= self._config.high_threshold:
                self._dwell_elapsed_s += dt_s
                if self._dwell_elapsed_s >= self._config.rise_dwell_s:
                    self._state = True
                    self._dwell_elapsed_s = 0.0
                    return TriggerEdge.RISING
            else:
                self._dwell_elapsed_s = 0.0
        elif value <= self._config.low_threshold:
            self._dwell_elapsed_s += dt_s
            if self._dwell_elapsed_s >= self._config.fall_dwell_s:
                self._state = False
                self._dwell_elapsed_s = 0.0
                return TriggerEdge.FALLING
        else:
            self._dwell_elapsed_s = 0.0
        return TriggerEdge.NONE
