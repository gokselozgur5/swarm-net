"""Model Predictive Control (MPC) trajectory tracker for swarm agents."""

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

Vec2 = Tuple[float, float]


@dataclass(frozen=True)
class MPCConfig:
    """Configuration for receding-horizon MPC tracking."""

    horizon: int = 8
    dt: float = 0.1
    q_pos: float = 4.0
    q_vel: float = 0.5
    r_acc: float = 0.1
    max_accel: float = 5.0

    def __post_init__(self) -> None:
        if self.horizon <= 0:
            raise ValueError("horizon must be positive")
        if self.dt <= 0.0:
            raise ValueError("dt must be positive")
        if self.r_acc < 0.0:
            raise ValueError("r_acc must be non-negative")
        if self.max_accel < 0.0:
            raise ValueError("max_accel must be non-negative")


@dataclass(frozen=True)
class MPCState:
    """2D kinematic state of a tracked agent."""

    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.x, self.y, self.vx, self.vy)):
            raise ValueError("MPCState fields must be finite")


class MPCTracker:
    """Receding-horizon quadratic trajectory tracker."""

    def __init__(self, config: MPCConfig | None = None) -> None:
        self.config = config or MPCConfig()

    def step_dynamics(self, state: MPCState, accel: Vec2) -> MPCState:
        """Advance kinematic state by one discrete time step."""
        dt = self.config.dt
        ax, ay = self._clamp_accel(accel)
        return MPCState(
            x=state.x + state.vx * dt + 0.5 * ax * dt * dt,
            y=state.y + state.vy * dt + 0.5 * ay * dt * dt,
            vx=state.vx + ax * dt,
            vy=state.vy + ay * dt,
        )

    def _clamp_accel(self, accel: Vec2) -> Vec2:
        if not (math.isfinite(accel[0]) and math.isfinite(accel[1])):
            raise ValueError("acceleration must be finite")
        lim = self.config.max_accel
        return (
            max(-lim, min(lim, accel[0])),
            max(-lim, min(lim, accel[1])),
        )

    def solve_step(self, state: MPCState, reference: Sequence[MPCState]) -> Vec2:
        """Compute optimal clamped acceleration over the receding horizon."""
        if not reference:
            return (0.0, 0.0)
        cfg = self.config
        dt = cfg.dt
        n = min(cfg.horizon, len(reference))
        ax_sum, ay_sum, weight_sum = 0.0, 0.0, 0.0
        for k in range(1, n + 1):
            ref = reference[k - 1]
            t = k * dt
            w = 1.0 / k
            px_err = ref.x - (state.x + state.vx * t)
            py_err = ref.y - (state.y + state.vy * t)
            vx_err = ref.vx - state.vx
            vy_err = ref.vy - state.vy
            gain = cfg.q_pos / (0.5 * t * t + cfg.r_acc)
            ax_sum += w * (gain * px_err + cfg.q_vel * vx_err)
            ay_sum += w * (gain * py_err + cfg.q_vel * vy_err)
            weight_sum += w
        return self._clamp_accel((ax_sum / weight_sum, ay_sum / weight_sum))

    def track(self, initial: MPCState, reference: Sequence[MPCState]) -> list[MPCState]:
        """Simulate closed-loop trajectory tracking over reference states."""
        trajectory = [initial]
        curr = initial
        for idx in range(len(reference)):
            accel = self.solve_step(curr, reference[idx:])
            curr = self.step_dynamics(curr, accel)
            trajectory.append(curr)
        return trajectory
