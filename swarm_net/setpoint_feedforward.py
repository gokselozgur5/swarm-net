"""RC stick-velocity feedforward controller with jitter reduction."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FeedforwardConfig:
    """Configuration for SetpointFeedforward."""

    gain: float
    smooth_cutoff_hz: float = 0.0
    jitter_threshold: float = 0.0
    transition: float = 0.0


class SetpointFeedforward:
    """RC stick-velocity feedforward controller."""

    def __init__(self, cfg: FeedforwardConfig) -> None:
        if not math.isfinite(cfg.gain) or cfg.gain < 0.0:
            raise ValueError(f"invalid gain: {cfg.gain}")
        if not math.isfinite(cfg.smooth_cutoff_hz) or cfg.smooth_cutoff_hz < 0.0:
            raise ValueError(f"invalid smooth_cutoff_hz: {cfg.smooth_cutoff_hz}")
        if not math.isfinite(cfg.jitter_threshold) or cfg.jitter_threshold < 0.0:
            raise ValueError(f"invalid jitter_threshold: {cfg.jitter_threshold}")
        if not math.isfinite(cfg.transition) or not (0.0 <= cfg.transition <= 1.0):
            raise ValueError(f"invalid transition: {cfg.transition}")
        self._cfg = cfg
        self._prev_setpoint: float | None = None
        self._filtered_ff = 0.0

    def reset(self) -> None:
        """Reset internal derivative and filter state."""
        self._prev_setpoint = None
        self._filtered_ff = 0.0

    def update(self, setpoint: float, dt_s: float) -> float:
        """Compute feedforward output for normalized stick setpoint and step dt_s."""
        if not math.isfinite(setpoint):
            raise ValueError(f"invalid setpoint: {setpoint}")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError(f"invalid dt_s: {dt_s}")
        if self._prev_setpoint is None:
            self._prev_setpoint = setpoint
            return 0.0
        delta = setpoint - self._prev_setpoint
        self._prev_setpoint = setpoint
        ff = (delta / dt_s) * self._cfg.gain
        if self._cfg.jitter_threshold > 0.0:
            abs_delta = abs(delta)
            if abs_delta < self._cfg.jitter_threshold:
                ff *= abs_delta / self._cfg.jitter_threshold
        if self._cfg.smooth_cutoff_hz > 0.0:
            rc = 1.0 / (2.0 * math.pi * self._cfg.smooth_cutoff_hz)
            alpha = dt_s / (rc + dt_s)
            self._filtered_ff += alpha * (ff - self._filtered_ff)
        else:
            self._filtered_ff = ff
        out = self._filtered_ff
        if self._cfg.transition > 0.0:
            scale = (1.0 - self._cfg.transition) + self._cfg.transition * min(abs(setpoint), 1.0)
            out *= scale
        return out
