"""Lightweight 2-state constant-velocity alpha-beta tracking filter."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AlphaBetaState:
    position: float
    velocity: float


class AlphaBetaTracker:
    """Constant-velocity alpha-beta tracking filter."""

    def __init__(self, alpha: float, beta: float) -> None:
        if not math.isfinite(alpha) or alpha <= 0.0 or alpha > 1.0:
            raise ValueError(f"alpha must be finite and in (0, 1], got {alpha}")
        if not math.isfinite(beta) or beta <= 0.0 or beta > 1.0:
            raise ValueError(f"beta must be finite and in (0, 1], got {beta}")
        self.alpha = alpha
        self.beta = beta
        self.state = AlphaBetaState(0.0, 0.0)
        self._initialized = False

    @classmethod
    def benedict_bordner(cls, alpha: float) -> "AlphaBetaTracker":
        """Create a tracker using Benedict-Bordner optimal beta = alpha^2 / (2 - alpha)."""
        if not math.isfinite(alpha) or alpha <= 0.0 or alpha > 1.0:
            raise ValueError(f"alpha must be finite and in (0, 1], got {alpha}")
        beta = (alpha * alpha) / (2.0 - alpha)
        return cls(alpha=alpha, beta=beta)

    def predict(self, dt: float) -> AlphaBetaState:
        """Predict state forward by dt seconds without a measurement."""
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"dt must be finite and > 0, got {dt}")
        return AlphaBetaState(
            position=self.state.position + self.state.velocity * dt,
            velocity=self.state.velocity,
        )

    def update(self, measurement: float, dt: float) -> AlphaBetaState:
        """Update the filter with a new position measurement after dt seconds."""
        if not math.isfinite(measurement):
            raise ValueError(f"measurement must be finite, got {measurement}")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"dt must be finite and > 0, got {dt}")
        if not self._initialized:
            self.state = AlphaBetaState(position=measurement, velocity=0.0)
            self._initialized = True
            return self.state
        pred = self.predict(dt)
        residual = measurement - pred.position
        self.state = AlphaBetaState(
            position=pred.position + self.alpha * residual,
            velocity=pred.velocity + (self.beta / dt) * residual,
        )
        return self.state

    def lookahead(self, steps: int, dt: float) -> AlphaBetaState:
        """Predict steps ahead at fixed step dt seconds."""
        if steps < 0:
            raise ValueError(f"steps must be >= 0, got {steps}")
        if not math.isfinite(steps):
            raise ValueError(f"steps must be finite, got {steps}")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"dt must be finite and > 0, got {dt}")
        return AlphaBetaState(
            position=self.state.position + self.state.velocity * steps * dt,
            velocity=self.state.velocity,
        )
