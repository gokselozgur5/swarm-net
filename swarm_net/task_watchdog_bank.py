"""Multi-channel software task watchdog bank for UAV flight-stack health."""

from dataclasses import dataclass
import math


@dataclass
class WatchdogChannel:
    """Single monitored subsystem watchdog channel."""

    channel_id: int
    timeout_s: float
    last_pet_s: float
    tripped: bool = False


class TaskWatchdogBank:
    """Tracks per-subsystem pet timestamps, deadline expiry, and tripped bitmask."""

    def __init__(self) -> None:
        self._channels: dict[int, WatchdogChannel] = {}

    def register(self, channel_id: int, timeout_s: float, now_s: float) -> None:
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError(f"invalid timeout_s: {timeout_s}")
        if not math.isfinite(now_s):
            raise ValueError(f"invalid now_s: {now_s}")
        if channel_id < 0 or channel_id >= 64 or len(self._channels) >= 64:
            raise ValueError(f"channel_id out of range: {channel_id}")
        if channel_id in self._channels:
            raise ValueError(f"duplicate channel_id: {channel_id}")
        self._channels[channel_id] = WatchdogChannel(channel_id, timeout_s, now_s)

    def pet(self, channel_id: int, now_s: float) -> None:
        if not math.isfinite(now_s):
            raise ValueError(f"invalid now_s: {now_s}")
        ch = self._channels.get(channel_id)
        if ch is None:
            raise KeyError(f"unknown channel_id: {channel_id}")
        ch.last_pet_s = now_s
        ch.tripped = False

    def evaluate_expired(self, now_s: float) -> int:
        if not math.isfinite(now_s):
            raise ValueError(f"invalid now_s: {now_s}")
        mask = 0
        for ch in self._channels.values():
            if now_s - ch.last_pet_s > ch.timeout_s:
                ch.tripped = True
            if ch.tripped:
                mask |= 1 << ch.channel_id
        return mask

    def all_healthy(self) -> bool:
        return all(not ch.tripped for ch in self._channels.values())
