"""Total Energy Control System (TECS) for fixed-wing UAVs."""

from __future__ import annotations

from dataclasses import dataclass
import math


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class TecsConfig:
    """Configuration parameters for the TECS controller."""

    kp_throttle: float = 0.25
    ki_throttle: float = 0.05
    kp_pitch: float = 0.35
    ki_pitch: float = 0.05
    pitch_weight: float = 1.0
    gravity: float = 9.80665
    min_throttle: float = 0.0
    max_throttle: float = 1.0
    min_pitch_rad: float = -0.45
    max_pitch_rad: float = 0.45


@dataclass(frozen=True)
class TecsOutput:
    """Output commands from one TECS update step."""

    throttle: float
    pitch_rad: float
    total_energy_rate_err: float
    energy_balance_rate_err: float


class TecsEnergyController:
    """Stateful Total Energy Control System (TECS) controller."""

    def __init__(self, config: TecsConfig | None = None) -> None:
        self.config = config or TecsConfig()
        self._throttle_integrator = 0.0
        self._pitch_integrator = 0.0

    def reset(self) -> None:
        """Reset internal integrators to zero."""
        self._throttle_integrator = 0.0
        self._pitch_integrator = 0.0

    @staticmethod
    def validate_inputs(
        airspeed_mps: float,
        airspeed_sp_mps: float,
        climb_rate_mps: float,
        climb_rate_sp_mps: float,
        dt: float,
    ) -> None:
        """Validate airspeed, climb rate, and time step inputs."""
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        if not math.isfinite(airspeed_mps) or airspeed_mps <= 0.0:
            raise ValueError("airspeed_mps must be finite and positive")
        if not math.isfinite(airspeed_sp_mps) or airspeed_sp_mps <= 0.0:
            raise ValueError("airspeed_sp_mps must be finite and positive")
        if not math.isfinite(climb_rate_mps) or not math.isfinite(climb_rate_sp_mps):
            raise ValueError("climb rates must be finite")

    def update(
        self,
        airspeed_mps: float,
        airspeed_sp_mps: float,
        climb_rate_mps: float,
        climb_rate_sp_mps: float,
        dt: float,
    ) -> TecsOutput:
        """Compute one TECS update step returning throttle and pitch commands."""
        self.validate_inputs(
            airspeed_mps, airspeed_sp_mps, climb_rate_mps, climb_rate_sp_mps, dt
        )
        g = self.config.gravity
        spe_rate = climb_rate_mps / airspeed_mps
        spe_rate_sp = climb_rate_sp_mps / airspeed_sp_mps
        ske_rate_err = (airspeed_sp_mps - airspeed_mps) / (g * dt)
        spe_rate_err = spe_rate_sp - spe_rate

        total_energy_rate_err = spe_rate_err + ske_rate_err
        w = _clamp(self.config.pitch_weight, 0.0, 2.0)
        energy_balance_rate_err = (2.0 - w) * spe_rate_err - w * ske_rate_err

        self._throttle_integrator += self.config.ki_throttle * total_energy_rate_err * dt
        raw_throttle = (
            self.config.kp_throttle * total_energy_rate_err + self._throttle_integrator
        )
        throttle = _clamp(
            raw_throttle, self.config.min_throttle, self.config.max_throttle
        )

        self._pitch_integrator += self.config.ki_pitch * energy_balance_rate_err * dt
        raw_pitch = (
            self.config.kp_pitch * energy_balance_rate_err + self._pitch_integrator
        )
        pitch_rad = _clamp(
            raw_pitch, self.config.min_pitch_rad, self.config.max_pitch_rad
        )

        return TecsOutput(
            throttle=throttle,
            pitch_rad=pitch_rad,
            total_energy_rate_err=total_energy_rate_err,
            energy_balance_rate_err=energy_balance_rate_err,
        )
