"""X-configuration quadrotor motor mixer with airmode desaturation and PWM clamping."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MixerConfig:
    """PWM output bounds for the motor mixer."""

    pwm_min: int = 1000
    pwm_max: int = 2000


@dataclass(frozen=True)
class MixerCommand:
    """Normalized thrust, roll, pitch, and yaw commands."""

    thrust: float
    roll: float
    pitch: float
    yaw: float


def mix_quad_motors(cmd: MixerCommand, cfg: MixerConfig = MixerConfig()) -> tuple[int, int, int, int]:
    """Mix X-quadrotor commands into four motor PWM values in [pwm_min, pwm_max]."""
    if cfg.pwm_min < 1000 or cfg.pwm_max > 2000 or cfg.pwm_min >= cfg.pwm_max:
        raise ValueError("Invalid PWM bounds")
    if not all(math.isfinite(v) for v in (cmd.thrust, cmd.roll, cmd.pitch, cmd.yaw)):
        raise ValueError("Non-finite mixer command")

    motors = [
        cmd.thrust - cmd.roll + cmd.pitch + cmd.yaw,
        cmd.thrust - cmd.roll - cmd.pitch - cmd.yaw,
        cmd.thrust + cmd.roll - cmd.pitch + cmd.yaw,
        cmd.thrust + cmd.roll + cmd.pitch - cmd.yaw,
    ]
    min_v, max_v = min(motors), max(motors)
    span = max_v - min_v
    if span > 1.0:
        motors = [(v - min_v) / span for v in motors]
    elif max_v > 1.0:
        shift = max_v - 1.0
        motors = [v - shift for v in motors]
    elif min_v < 0.0:
        motors = [v - min_v for v in motors]

    pwm_span = cfg.pwm_max - cfg.pwm_min
    out = [
        max(cfg.pwm_min, min(cfg.pwm_max, int(math.floor(cfg.pwm_min + max(0.0, min(1.0, v)) * pwm_span + 0.5))))
        for v in motors
    ]
    return (out[0], out[1], out[2], out[3])
