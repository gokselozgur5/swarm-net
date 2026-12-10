"""MSB-first arbitrary bit-width telemetry bitfield packer and unpacker."""

from __future__ import annotations


def _validate_width(width: int) -> None:
    if not (1 <= width <= 64):
        raise ValueError(f"bit width {width} must be in 1..=64")


class BitPacker:
    """MSB-first bit-stream packer for compact telemetry bitfields."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._bit_len = 0

    @property
    def bit_len(self) -> int:
        return self._bit_len

    def write_bits(self, value: int, width: int) -> None:
        _validate_width(width)
        if value < 0 or value >= (1 << width):
            raise ValueError(f"value {value} exceeds {width}-bit capacity")
        for shift in range(width - 1, -1, -1):
            bit = (value >> shift) & 1
            byte_idx = self._bit_len // 8
            bit_in_byte = 7 - (self._bit_len % 8)
            if byte_idx == len(self._buf):
                self._buf.append(0)
            self._buf[byte_idx] |= bit << bit_in_byte
            self._bit_len += 1

    def to_bytes(self) -> bytes:
        return bytes(self._buf)


class BitUnpacker:
    """MSB-first bit-stream unpacker for compact telemetry bitfields."""

    def __init__(self, data: bytes | bytearray) -> None:
        self._buf = bytes(data)
        self._bit_pos = 0

    @property
    def remaining_bits(self) -> int:
        return len(self._buf) * 8 - self._bit_pos

    def read_bits(self, width: int) -> int:
        _validate_width(width)
        if width > self.remaining_bits:
            raise EOFError(f"need {width} bits, only {self.remaining_bits} available")
        out = 0
        for _ in range(width):
            byte_idx = self._bit_pos // 8
            bit_in_byte = 7 - (self._bit_pos % 8)
            bit = (self._buf[byte_idx] >> bit_in_byte) & 1
            out = (out << 1) | bit
            self._bit_pos += 1
        return out
