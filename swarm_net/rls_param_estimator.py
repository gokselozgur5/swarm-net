"""Two-parameter Recursive Least Squares (RLS) online estimator."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RlsConfig:
    forgetting_factor: float = 0.98
    initial_p: float = 100.0


class RlsParamEstimator:
    """Online 2-parameter RLS estimator for inflight drag and thrust slope ID."""

    def __init__(self, config: RlsConfig | None = None) -> None:
        cfg = config or RlsConfig()
        if not math.isfinite(cfg.forgetting_factor) or not (0.0 < cfg.forgetting_factor <= 1.0):
            raise ValueError("forgetting_factor must be finite and in (0, 1]")
        if not math.isfinite(cfg.initial_p) or cfg.initial_p <= 0.0:
            raise ValueError("initial_p must be finite and > 0")
        self.lam = cfg.forgetting_factor
        self.theta = [0.0, 0.0]
        self.p = [[cfg.initial_p, 0.0], [0.0, cfg.initial_p]]
        self.updates = 0

    def predict(self, phi: tuple[float, float] | list[float]) -> float:
        return phi[0] * self.theta[0] + phi[1] * self.theta[1]

    def update(self, phi: tuple[float, float] | list[float], y: float) -> tuple[float, float]:
        if not (math.isfinite(phi[0]) and math.isfinite(phi[1]) and math.isfinite(y)):
            raise ValueError("phi and y must be finite")
        p_phi = [
            self.p[0][0] * phi[0] + self.p[0][1] * phi[1],
            self.p[1][0] * phi[0] + self.p[1][1] * phi[1],
        ]
        denom = self.lam + phi[0] * p_phi[0] + phi[1] * p_phi[1]
        k = [p_phi[0] / denom, p_phi[1] / denom]
        err = y - self.predict(phi)
        self.theta[0] += k[0] * err
        self.theta[1] += k[1] * err
        inv_lam = 1.0 / self.lam
        for i in range(2):
            for j in range(2):
                self.p[i][j] = (self.p[i][j] - k[i] * p_phi[j]) * inv_lam
        self.updates += 1
        return (self.theta[0], self.theta[1])
