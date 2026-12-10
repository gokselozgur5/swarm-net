"""RFC-style Fletcher-16 (mod 255) checksum, check-byte generator, and packet verifier."""

from __future__ import annotations


class Fletcher16State:
    """Streaming state for incremental Fletcher-16 checksum computation."""

    def __init__(self) -> None:
        self.sum1: int = 0
        self.sum2: int = 0

    def update(self, data: bytes | bytearray | memoryview) -> None:
        """Feed bytes into the Fletcher-16 accumulators."""
        for byte in data:
            self.sum1 = (self.sum1 + byte) % 255
            self.sum2 = (self.sum2 + self.sum1) % 255

    def digest(self) -> int:
        """Return the current 16-bit checksum (sum2 << 8) | sum1."""
        return (self.sum2 << 8) | self.sum1

    def reset(self) -> None:
        """Reset the internal accumulators to zero."""
        self.sum1 = 0
        self.sum2 = 0


def fletcher16(data: bytes | bytearray | memoryview) -> int:
    """Compute the 16-bit Fletcher-16 checksum over data."""
    state = Fletcher16State()
    state.update(data)
    return state.digest()


def check_bytes(data: bytes | bytearray | memoryview) -> bytes:
    """Compute the two check bytes that yield a zero checksum when appended."""
    digest = fletcher16(data)
    f0 = digest & 0xFF
    f1 = (digest >> 8) & 0xFF
    c0 = (255 - ((f0 + f1) % 255)) % 255
    c1 = (255 - ((f0 + c0) % 255)) % 255
    return bytes((c0, c1))


def verify_packet(packet: bytes | bytearray | memoryview) -> bool:
    """Verify a packet ending with two Fletcher-16 check bytes."""
    return len(packet) >= 2 and fletcher16(packet) == 0
