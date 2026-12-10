"""Fixed-gain 1D alpha-beta-gamma constant-acceleration kinematic tracker."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AbgConfig:
    alpha: float
    beta: float
    gamma: float


@dataclass(frozen=True)
class AbgState:
    pos: float = 0.0
    vel: float = 0.0
    acc: float = 0.0


@dataclass(frozen=True)
class AbgUpdate:
    state: AbgState
    residual: float


class AlphaBetaGammaFlt:
    def __init__(self, config: AbgConfig, initial: AbgState | None = None) -> None:
        if not (math.isfinite(config.alpha) and 0.0 < config.alpha <= 1.0):
            raise ValueError("alpha must be finite and in (0, 1]")
        if not (math.isfinite(config.beta) and 0.0 <= config.beta <= 2.0):
            raise ValueError("beta must be finite and in [0, 2]")
        if not (math.isfinite(config.gamma) and 0.0 <= config.gamma <= 2.0):
            raise ValueError("gamma must be finite and in [0, 2]")
        init = initial if initial is not None else AbgState()
        if not all(math.isfinite(v) for v in (init.pos, init.vel, init.acc)):
            raise ValueError("initial state must be finite")
        self._config = config
        self._state = init

    @property
    def state(self) -> AbgState:
        return self._state

    def predict(self, dt: float) -> AbgState:
        if not math.isfinite(dt):
            raise ValueError("dt must be finite")
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        s = self._state
        return AbgState(
            pos=s.pos + s.vel * dt + 0.5 * s.acc * dt * dt,
            vel=s.vel + s.acc * dt,
            acc=s.acc,
        )

    def update(self, measurement: float, dt: float) -> AbgUpdate:
        if not math.isfinite(measurement):
            raise ValueError("measurement must be finite")
        pred = self.predict(dt)
        residual = measurement - pred.pos
        next_state = AbgState(
            pos=pred.pos + self._config.alpha * residual,
            vel=pred.vel + (self._config.beta / dt) * residual,
            acc=pred.acc + (2.0 * self._config.gamma / (dt * dt)) * residual,
        )
        self._state = next_state
        return AbgUpdate(state=next_state, residual=residual)
