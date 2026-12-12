"""Fixed-capacity pre-trigger/post-trigger blackbox flight-recorder ring buffer."""

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Generic, List, TypeVar

T = TypeVar("T")


class BlackboxState(str, Enum):
    RECORDING = "recording"
    POST_TRIGGER_COUNTDOWN = "post_trigger_countdown"
    FROZEN = "frozen"


@dataclass(frozen=True)
class BlackboxConfig:
    capacity: int
    post_trigger_samples: int = 0


class BlackboxRingBuffer(Generic[T]):
    """Fixed-capacity ring buffer with crash-freeze latch and chronological export."""

    def __init__(self, config: BlackboxConfig) -> None:
        if config.capacity <= 0:
            raise ValueError("capacity must be greater than zero")
        if not math.isfinite(config.post_trigger_samples):
            raise ValueError("post_trigger_samples must be finite")
        if config.post_trigger_samples < 0 or config.post_trigger_samples > config.capacity:
            raise ValueError("post_trigger_samples must be in [0, capacity]")
        self._config = config
        self._buf: Deque[T] = deque(maxlen=config.capacity)
        self._state = BlackboxState.RECORDING
        self._post_trigger_remaining = 0

    @property
    def capacity(self) -> int:
        return self._config.capacity

    @property
    def state(self) -> BlackboxState:
        return self._state

    @property
    def is_frozen(self) -> bool:
        return self._state == BlackboxState.FROZEN

    @property
    def post_trigger_remaining(self) -> int:
        return self._post_trigger_remaining

    def __len__(self) -> int:
        return len(self._buf)

    def push(self, item: T) -> bool:
        if self._state == BlackboxState.FROZEN:
            return False
        self._buf.append(item)
        if self._state == BlackboxState.POST_TRIGGER_COUNTDOWN:
            self._post_trigger_remaining -= 1
            if self._post_trigger_remaining == 0:
                self._state = BlackboxState.FROZEN
        return True

    def trigger(self) -> bool:
        if self._state != BlackboxState.RECORDING:
            return False
        if self._config.post_trigger_samples == 0:
            self._state = BlackboxState.FROZEN
        else:
            self._post_trigger_remaining = self._config.post_trigger_samples
            self._state = BlackboxState.POST_TRIGGER_COUNTDOWN
        return True

    def reset(self) -> None:
        self._buf.clear()
        self._state = BlackboxState.RECORDING
        self._post_trigger_remaining = 0

    def snapshot(self) -> List[T]:
        return list(self._buf)
