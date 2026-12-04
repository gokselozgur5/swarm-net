"""HMAC-SHA256 frame signing, replay-nonce window, and key rotation."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import hashlib
import hmac
import secrets


@dataclass(frozen=True)
class SignedFrame:
    """Authenticated mesh frame carrying key id, nonce, payload, and MAC."""

    key_id: str
    nonce: str
    payload: bytes
    mac: str


class NonceWindow:
    """Bounded FIFO window rejecting duplicate nonces to prevent replay."""

    def __init__(self, capacity: int = 1024) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._order: deque[str] = deque()
        self._seen: set[str] = set()

    def accept(self, nonce: str) -> bool:
        """Record nonce and return False if already seen in the window."""
        if not nonce or nonce in self._seen:
            return False
        if len(self._order) >= self._capacity:
            evicted = self._order.popleft()
            self._seen.discard(evicted)
        self._order.append(nonce)
        self._seen.add(nonce)
        return True
