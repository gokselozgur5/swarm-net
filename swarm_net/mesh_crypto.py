"""HMAC-SHA256 frame signing, replay-nonce window, and key rotation."""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import hashlib
import hmac
import struct

_U64_MAX = (1 << 64) - 1


@dataclass(frozen=True)
class SignedFrame:
    """Authenticated mesh frame carrying key id, nonce, payload, MAC, and sender."""

    key_id: str
    nonce: str
    payload: bytes
    mac: str
    sender_id: str = ""


class NonceWindow:
    """Replay window over monotonic u64 nonces."""

    def __init__(self, capacity: int = 1024) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._mask = (1 << capacity) - 1
        self._highest: int | None = None
        self._bitmap: int = 0

    def accept(self, nonce: str) -> bool:
        """Record a u64 nonce and return False on replay or out-of-window reuse."""
        if not nonce or any(ord(ch) < 0x20 or ord(ch) == 0x7F for ch in nonce):
            return False
        if not nonce.isdigit():
            return False
        value = int(nonce)
        if value > _U64_MAX:
            return False
        return self._accept_numeric(value)

    def _accept_numeric(self, value: int) -> bool:
        cap = self._capacity
        if self._highest is None:
            self._highest = value
            self._bitmap = 1
            return True
        if value > self._highest:
            shift = value - self._highest
            self._bitmap = 0 if shift >= cap else (self._bitmap << shift) & self._mask
            self._bitmap |= 1
            self._highest = value
            return True
        delta = self._highest - value
        if delta >= cap or (self._bitmap & (1 << delta)) != 0:
            return False
        self._bitmap |= 1 << delta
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
        self._window_capacity = window_capacity
        self._windows: OrderedDict[tuple[str, str], NonceWindow] = OrderedDict()
        self._next_nonce = 0

    def rotate_key(self, new_key_id: str, new_secret: bytes) -> None:
        """Promote a new active key while retaining only the previous key."""
        if not new_key_id or not new_secret:
            raise ValueError("new_key_id and new_secret must be non-empty")
        if new_key_id == self._active_key_id:
            raise ValueError("new_key_id must differ from active key_id")
        if self._previous_key_id is not None:
            self._keys.pop(self._previous_key_id, None)
            self._evict_key_windows(self._previous_key_id)
        self._previous_key_id = self._active_key_id
        self._active_key_id = new_key_id
        self._keys[new_key_id] = new_secret
        self._evict_key_windows(new_key_id)

    def _evict_key_windows(self, key_id: str) -> None:
        for win_key in [k for k in self._windows if k[0] == key_id]:
            del self._windows[win_key]

    def sign(self, payload: bytes, nonce: str | None = None, sender_id: str = "") -> SignedFrame:
        """Sign payload using the active key, sender id, and a fresh or provided nonce."""
        if nonce is None:
            if self._next_nonce > _U64_MAX:
                raise ValueError("nonce counter exhausted")
            frame_nonce = str(self._next_nonce)
            self._next_nonce += 1
        else:
            frame_nonce = nonce
        secret = self._keys[self._active_key_id]
        mac = self._compute_mac(secret, self._active_key_id, sender_id, frame_nonce, payload)
        return SignedFrame(self._active_key_id, frame_nonce, payload, mac, sender_id)

    def verify(self, frame: SignedFrame) -> bool:
        """Verify frame MAC in constant time and reject replayed nonces."""
        secret = self._keys.get(frame.key_id)
        if secret is None:
            return False
        expected = self._compute_mac(secret, frame.key_id, frame.sender_id, frame.nonce, frame.payload)
        if not hmac.compare_digest(expected, frame.mac):
            return False
        key = (frame.key_id, frame.sender_id)
        window = self._windows.get(key)
        if window is None:
            while len(self._windows) >= self._window_capacity:
                self._windows.popitem(last=False)
            window = NonceWindow(capacity=self._window_capacity)
            self._windows[key] = window
        else:
            self._windows.move_to_end(key)
        return window.accept(frame.nonce)

    @staticmethod
    def _compute_mac(secret: bytes, key_id: str, sender_id: str, nonce: str, payload: bytes) -> str:
        parts = (key_id.encode("utf-8"), sender_id.encode("utf-8"), nonce.encode("utf-8"), payload)
        msg = b"".join(struct.pack(">I", len(part)) + part for part in parts)
        return hmac.new(secret, msg, hashlib.sha256).hexdigest()
