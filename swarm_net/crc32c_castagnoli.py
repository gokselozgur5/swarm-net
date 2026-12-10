"""CRC-32C (Castagnoli) checksum and streaming integrity verifier."""

from __future__ import annotations

CRC32C_POLY: int = 0x82F63B78
CRC32C_INIT: int = 0xFFFFFFFF
CRC32C_XOR_OUT: int = 0xFFFFFFFF


def _build_table() -> tuple[int, ...]:
    table: list[int] = []
    for idx in range(256):
        crc = idx
        for _ in range(8):
            crc = (crc >> 1) ^ CRC32C_POLY if (crc & 1) else (crc >> 1)
        table.append(crc)
    return tuple(table)


_CRC32C_TABLE: tuple[int, ...] = _build_table()


class Crc32cState:
    """Streaming CRC-32C Castagnoli checksum state."""

    def __init__(self, init: int = CRC32C_INIT, xor_out: int = CRC32C_XOR_OUT) -> None:
        self._init = init & 0xFFFFFFFF
        self._xor_out = xor_out & 0xFFFFFFFF
        self._state = self._init

    def reset(self) -> None:
        """Reset the streaming state to the initial value."""
        self._state = self._init

    def update(self, data: bytes | bytearray | memoryview) -> None:
        """Feed bytes into the streaming CRC-32C state."""
        state = self._state
        table = _CRC32C_TABLE
        for byte in data:
            state = (state >> 8) ^ table[(state ^ byte) & 0xFF]
        self._state = state

    def finalize(self) -> int:
        """Return the finalized 32-bit CRC-32C checksum."""
        return (self._state ^ self._xor_out) & 0xFFFFFFFF


def crc32c(data: bytes | bytearray | memoryview) -> int:
    """Compute the CRC-32C Castagnoli checksum for a byte buffer."""
    hasher = Crc32cState()
    hasher.update(data)
    return hasher.finalize()


def verify_crc32c(data: bytes | bytearray | memoryview, expected: int) -> bool:
    """Verify that a byte buffer matches an expected CRC-32C checksum."""
    return crc32c(data) == (expected & 0xFFFFFFFF)
