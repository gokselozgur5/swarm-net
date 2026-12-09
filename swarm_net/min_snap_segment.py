"""Fifth-order minimum-jerk quintic polynomial trajectory segment solver."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Boundary1D:
    p0: float
    v0: float
    a0: float
    p1: float
    v1: float
    a1: float


@dataclass(frozen=True)
class Sample1D:
    pos: float
    vel: float
    acc: float
    jerk: float


@dataclass(frozen=True)
class Sample3D:
    pos: tuple[float, float, float]
    vel: tuple[float, float, float]
    acc: tuple[float, float, float]
    jerk: tuple[float, float, float]


class Quintic1D:
    def __init__(self, coeffs: tuple[float, float, float, float, float, float], duration: float) -> None:
        self.coeffs = coeffs
        self.duration = duration

    @classmethod
    def solve(cls, b: Boundary1D, duration: float) -> "Quintic1D":
        if not math.isfinite(duration) or duration <= 0.0:
            raise ValueError("duration must be finite and > 0")
        if not all(math.isfinite(v) for v in (b.p0, b.v0, b.a0, b.p1, b.v1, b.a1)):
            raise ValueError("boundary values must be finite")
        t = duration
        t2 = t * t
        t3, t4, t5 = t2 * t, t2 * t2, t2 * t2 * t
        c0, c1, c2 = b.p0, b.v0, 0.5 * b.a0
        dp = b.p1 - (c0 + c1 * t + c2 * t2)
        dv = b.v1 - (c1 + 2.0 * c2 * t)
        da = b.a1 - 2.0 * c2
        c3 = 10.0 * dp / t3 - 4.0 * dv / t2 + 0.5 * da / t
        c4 = -15.0 * dp / t4 + 7.0 * dv / t3 - da / t2
        c5 = 6.0 * dp / t5 - 3.0 * dv / t4 + 0.5 * da / t3
        return cls((c0, c1, c2, c3, c4, c5), duration)

    def eval(self, t: float) -> Sample1D:
        tau = max(0.0, min(t, self.duration))
        t2, t3, t4, t5 = tau * tau, tau**3, tau**4, tau**5
        c0, c1, c2, c3, c4, c5 = self.coeffs
        return Sample1D(
            pos=c0 + c1 * tau + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5,
            vel=c1 + 2.0 * c2 * tau + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4,
            acc=2.0 * c2 + 6.0 * c3 * tau + 12.0 * c4 * t2 + 20.0 * c5 * t3,
            jerk=6.0 * c3 + 24.0 * c4 * tau + 60.0 * c5 * t2,
        )


class Quintic3D:
    def __init__(self, x: Quintic1D, y: Quintic1D, z: Quintic1D) -> None:
        self.x, self.y, self.z = x, y, z

    @classmethod
    def solve(cls, bx: Boundary1D, by: Boundary1D, bz: Boundary1D, duration: float) -> "Quintic3D":
        return cls(
            Quintic1D.solve(bx, duration),
            Quintic1D.solve(by, duration),
            Quintic1D.solve(bz, duration),
        )

    def eval(self, t: float) -> Sample3D:
        sx, sy, sz = self.x.eval(t), self.y.eval(t), self.z.eval(t)
        return Sample3D(
            pos=(sx.pos, sy.pos, sz.pos),
            vel=(sx.vel, sy.vel, sz.vel),
            acc=(sx.acc, sy.acc, sz.acc),
            jerk=(sx.jerk, sy.jerk, sz.jerk),
        )
