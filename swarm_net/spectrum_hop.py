"""Cognitive FHSS spectrum sensing and anti-jamming channel hopper."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math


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

    def sense(self, channel: int, noise_dbm: float, loss_rate: float = 0.0) -> ChannelMetric:
        """Update channel EMA metrics and evaluate jamming status."""
        if channel not in self._metrics:
            raise ValueError(f"unknown channel: {channel}")
        if not math.isfinite(noise_dbm):
            raise ValueError("noise_dbm must be finite")
        if not 0.0 <= loss_rate <= 1.0:
            raise ValueError("loss_rate must be in [0, 1]")
        metric = self._metrics[channel]
        alpha = self.config.ema_alpha
        if metric.samples == 0:
            metric.noise_dbm = noise_dbm
            metric.loss_rate = loss_rate
        else:
            previous_noise_dbm = metric.noise_dbm
            if noise_dbm == previous_noise_dbm:
                metric.noise_dbm = noise_dbm
            else:
                metric.noise_dbm = alpha * noise_dbm + (1.0 - alpha) * metric.noise_dbm
            previous_loss_rate = metric.loss_rate
            if loss_rate == previous_loss_rate:
                metric.loss_rate = loss_rate
            else:
                metric.loss_rate = alpha * loss_rate + (1.0 - alpha) * metric.loss_rate
        metric.samples += 1
        if not math.isfinite(self.config.jam_rssi_threshold_dbm):
            raise ValueError("jam_rssi_threshold_dbm must be finite")
        if not math.isfinite(self.config.jam_loss_threshold):
            raise ValueError("jam_loss_threshold must be finite")
        metric.jammed = (
            metric.noise_dbm >= self.config.jam_rssi_threshold_dbm
            or metric.loss_rate >= self.config.jam_loss_threshold
        )
        return metric

    def is_jammed(self, channel: int) -> bool:
        """Return whether a channel is currently marked jammed."""
        if channel not in self._metrics:
            raise ValueError(f"unknown channel: {channel}")
        return self._metrics[channel].jammed

    def healthy_channels(self) -> list[int]:
        """Return ordered list of non-jammed channels."""
        return [ch for ch in self.config.channels if not self._metrics[ch].jammed]

    def next_channel(self, slot: int | None = None) -> int:
        """Select next hop channel using deterministic FHSS over healthy bands."""
        hop_slot = self._slot if slot is None else slot
        if slot is None:
            self._slot += 1
        candidates = self.healthy_channels()
        if not candidates:
            return min(self.config.channels, key=lambda ch: self._metrics[ch].noise_dbm)
        digest = hashlib.sha256(f"{self.config.seed}:{hop_slot}".encode("utf-8")).digest()
        idx = int.from_bytes(digest[:4], "big") % len(candidates)
        return candidates[idx]

    def reset_channel(self, channel: int) -> None:
        """Clear jamming state and reset metrics for a channel."""
        if channel not in self._metrics:
            raise ValueError(f"unknown channel: {channel}")
        self._metrics[channel] = ChannelMetric()
