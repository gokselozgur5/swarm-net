"""HMAC-SHA256 frame signing, replay-nonce window, and key rotation."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import hmac
import secrets
import struct


@dataclass(frozen=True)
class SignedFrame:
    """Authenticated mesh frame carrying key id, nonce, payload, MAC, and sender."""

    key_id: str
    nonce: str
    payload: bytes
    mac: str
    sender_id: str = ""


class NonceWindow:
    """Replay window: numeric high-water bitmap plus opaque nonce retention."""

    def __init__(self, capacity: int = 1024) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._mask = (1 << capacity) - 1
        self._highest: int | None = None
        self._bitmap: int = 0
        self._opaque_seen: dict[str, None] = {}

    def accept(self, nonce: str) -> bool:
        """Record nonce and return False on replay or out-of-window reuse."""
        if not nonce or any(ord(ch) < 0x20 or ord(ch) == 0x7F for ch in nonce):
            return False
        try:
            value = int(nonce)
        except ValueError:
            return self._accept_opaque(nonce)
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

    def _accept_opaque(self, nonce: str) -> bool:
        if nonce in self._opaque_seen:
            return False
        if len(self._opaque_seen) >= self._capacity:
            del self._opaque_seen[next(iter(self._opaque_seen))]
        self._opaque_seen[nonce] = None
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
        self._windows: dict[tuple[str, str], NonceWindow] = {}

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
        frame_nonce = nonce if nonce is not None else secrets.token_hex(16)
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
        window = self._windows.setdefault(
            (frame.key_id, frame.sender_id), NonceWindow(capacity=self._window_capacity)
        )
        return window.accept(frame.nonce)

    @staticmethod
    def _compute_mac(secret: bytes, key_id: str, sender_id: str, nonce: str, payload: bytes) -> str:
        parts = (key_id.encode("utf-8"), sender_id.encode("utf-8"), nonce.encode("utf-8"), payload)
        msg = b"".join(struct.pack(">I", len(part)) + part for part in parts)
        return hmac.new(secret, msg, hashlib.sha256).hexdigest()
