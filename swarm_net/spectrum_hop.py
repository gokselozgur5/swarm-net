"""Cognitive FHSS spectrum sensing and anti-jamming channel hopper."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib


@dataclass(frozen=True)
class SpectrumConfig:
    """Configuration for cognitive FHSS channel hopping."""

    channels: tuple[int, ...] = (1, 6, 11, 36, 40, 44, 48)
    jam_rssi_threshold_dbm: float = -65.0
    jam_loss_threshold: float = 0.4
    ema_alpha: float = 0.3
    seed: str = "swarm-fhss"

    def __post_init__(self) -> None:
        if not self.channels:
            raise ValueError("channels must not be empty")
        if not 0.0 < self.ema_alpha <= 1.0:
            raise ValueError("ema_alpha must be in (0, 1]")


@dataclass
class ChannelMetric:
    """Tracked interference and packet loss state for a single channel."""

    noise_dbm: float = -95.0
    loss_rate: float = 0.0
    jammed: bool = False
    samples: int = 0


class SpectrumHopper:
    """Adaptive FHSS channel hopper avoiding jammed bands."""

    def __init__(self, config: SpectrumConfig | None = None) -> None:
        self.config = config or SpectrumConfig()
        self._metrics: dict[int, ChannelMetric] = {
            ch: ChannelMetric() for ch in self.config.channels
        }
        self._slot: int = 0
