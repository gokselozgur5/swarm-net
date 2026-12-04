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


class MeshCrypto:
    """Signs and verifies mesh frames with HMAC-SHA256 and key rotation."""

    def __init__(
        self,
        key_id: str,
        secret: bytes,
        window_capacity: int = 1024,
    ) -> None:
        if not key_id or not secret:
            raise ValueError("key_id and secret must be non-empty")
        self._active_key_id = key_id
        self._keys: dict[str, bytes] = {key_id: secret}
        self._previous_key_id: str | None = None
        self._nonces = NonceWindow(capacity=window_capacity)

    def rotate_key(self, new_key_id: str, new_secret: bytes) -> None:
        """Promote a new active key while retaining only the previous key."""
        if not new_key_id or not new_secret:
            raise ValueError("new_key_id and new_secret must be non-empty")
        if new_key_id == self._active_key_id:
            raise ValueError("new_key_id must differ from active key_id")
        if self._previous_key_id is not None:
            self._keys.pop(self._previous_key_id, None)
        self._previous_key_id = self._active_key_id
        self._active_key_id = new_key_id
        self._keys[new_key_id] = new_secret

    def sign(self, payload: bytes, nonce: str | None = None) -> SignedFrame:
        """Sign payload using the active key and a fresh or provided nonce."""
        frame_nonce = nonce if nonce is not None else secrets.token_hex(16)
        secret = self._keys[self._active_key_id]
        mac = self._compute_mac(secret, self._active_key_id, frame_nonce, payload)
        return SignedFrame(self._active_key_id, frame_nonce, payload, mac)

    def verify(self, frame: SignedFrame) -> bool:
        """Verify frame MAC in constant time and reject replayed nonces."""
        secret = self._keys.get(frame.key_id)
        if secret is None:
            return False
        expected = self._compute_mac(secret, frame.key_id, frame.nonce, frame.payload)
        if not hmac.compare_digest(expected, frame.mac):
            return False
        return self._nonces.accept(frame.nonce)

    @staticmethod
    def _compute_mac(secret: bytes, key_id: str, nonce: str, payload: bytes) -> str:
        msg = key_id.encode("utf-8") + b"\x00" + nonce.encode("utf-8") + b"\x00" + payload
        return hmac.new(secret, msg, hashlib.sha256).hexdigest()
