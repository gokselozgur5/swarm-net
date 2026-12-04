"""Model Predictive Control (MPC) trajectory tracker for swarm agents."""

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


@dataclass(frozen=True)
class MPCState:
    """2D kinematic state of a tracked agent."""

    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0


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
        lim = self.config.max_accel
        return (
            max(-lim, min(lim, accel[0])),
            max(-lim, min(lim, accel[1])),
        )
