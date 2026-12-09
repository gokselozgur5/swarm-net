"""Time-optimal 1D trapezoidal/triangular velocity profile generator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TrapezoidState:
    pos: float
    vel: float
    acc: float


class TrapezoidProfile:
    def __init__(self, distance: float, v_max: float, a_max: float) -> None:
        if not math.isfinite(distance):
            raise ValueError("distance must be finite")
        if not math.isfinite(v_max) or v_max <= 0.0:
            raise ValueError("v_max must be finite and positive")
        if not math.isfinite(a_max) or a_max <= 0.0:
            raise ValueError("a_max must be finite and positive")
        self.distance = float(distance)
        self.sign = -1.0 if distance < 0.0 else 1.0
        self.a_max = float(a_max)
        d_abs = abs(self.distance)
        d_ramp = (v_max * v_max) / self.a_max
        if d_abs >= d_ramp:
            self.v_peak = float(v_max)
            self.t_acc = self.v_peak / self.a_max
            self.t_cruise = (d_abs - d_ramp) / self.v_peak
        else:
            self.v_peak = math.sqrt(self.a_max * d_abs)
            self.t_acc = self.v_peak / self.a_max
            self.t_cruise = 0.0
        self.t_total = 2.0 * self.t_acc + self.t_cruise

    def evaluate(self, t: float) -> TrapezoidState:
        if not math.isfinite(t) or t <= 0.0 or self.t_total == 0.0:
            return TrapezoidState(0.0, 0.0, 0.0)
        if t >= self.t_total:
            return TrapezoidState(self.distance, 0.0, 0.0)
        if t < self.t_acc:
            return TrapezoidState(
                self.sign * 0.5 * self.a_max * t * t,
                self.sign * self.a_max * t,
                self.sign * self.a_max,
            )
        if t < self.t_acc + self.t_cruise:
            dt = t - self.t_acc
            p_acc = 0.5 * self.a_max * self.t_acc * self.t_acc
            return TrapezoidState(
                self.sign * (p_acc + self.v_peak * dt),
                self.sign * self.v_peak,
                0.0,
            )
        rem = self.t_total - t
        return TrapezoidState(
            self.distance - self.sign * 0.5 * self.a_max * rem * rem,
            self.sign * self.a_max * rem,
            -self.sign * self.a_max,
        )
