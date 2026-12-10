"""Priority-ordered UAV RGB status-LED blink and breathe pattern synthesizer."""

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass(frozen=True)
class LedStatusFlags:
    failsafe: bool = False
    low_battery: bool = False
    gps_lock: bool = False
    armed: bool = False


@dataclass(frozen=True)
class LedPatternConfig:
    blink_hz: float = 2.0
    breathe_hz: float = 0.5
    duty_cycle: float = 0.5


@dataclass(frozen=True)
class LedFrame:
    r: float
    g: float
    b: float
    waveform: str


def _select_pattern(flags: LedStatusFlags) -> Tuple[Tuple[float, float, float], str, float]:
    if flags.failsafe:
        return (1.0, 0.0, 0.0), "blink", 2.0
    if flags.low_battery:
        return (1.0, 0.5, 0.0), "blink", 1.0
    if flags.armed and flags.gps_lock:
        return (0.0, 1.0, 0.0), "solid", 1.0
    if flags.armed:
        return (1.0, 1.0, 0.0), "breathe", 1.0
    if flags.gps_lock:
        return (0.0, 0.4, 1.0), "breathe", 1.0
    return (0.0, 0.5, 0.5), "breathe", 1.0


def synthesize_led_frame(
    flags: LedStatusFlags,
    t_sec: float,
    cfg: LedPatternConfig = LedPatternConfig(),
) -> LedFrame:
    if not math.isfinite(t_sec) or t_sec < 0.0:
        raise ValueError("t_sec must be finite and non-negative")
    if not math.isfinite(cfg.blink_hz) or cfg.blink_hz <= 0.0:
        raise ValueError("blink_hz must be finite and positive")
    if not math.isfinite(cfg.breathe_hz) or cfg.breathe_hz <= 0.0:
        raise ValueError("breathe_hz must be finite and positive")
    if not math.isfinite(cfg.duty_cycle) or not (0.0 <= cfg.duty_cycle <= 1.0):
        raise ValueError("duty_cycle must be finite and in [0.0, 1.0]")

    rgb, waveform, rate_mult = _select_pattern(flags)
    if waveform == "solid":
        gain = 1.0
    elif waveform == "blink":
        phase = (t_sec * cfg.blink_hz * rate_mult) % 1.0
        gain = 1.0 if phase < cfg.duty_cycle else 0.0
    else:
        gain = 0.5 * (1.0 - math.cos(2.0 * math.pi * cfg.breathe_hz * t_sec))
    return LedFrame(rgb[0] * gain, rgb[1] * gain, rgb[2] * gain, waveform)
