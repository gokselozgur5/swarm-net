"""Intel HEX firmware-image record parser and encoder."""

from dataclasses import dataclass
from enum import IntEnum


class RecordType(IntEnum):
    DATA = 0x00
    END_OF_FILE = 0x01
    EXTENDED_SEGMENT_ADDRESS = 0x02
    START_SEGMENT_ADDRESS = 0x03
    EXTENDED_LINEAR_ADDRESS = 0x04
    START_LINEAR_ADDRESS = 0x05


@dataclass(frozen=True)
class IntelHexRecord:
    byte_count: int
    address: int
    record_type: RecordType
    data: bytes


def compute_checksum(raw: bytes) -> int:
    """Compute Intel HEX two's-complement checksum over raw record bytes."""
    return ((~sum(raw)) + 1) & 0xFF


def parse_record(line: str) -> IntelHexRecord:
    """Parse a single Intel HEX record line (`:...`) and verify its checksum."""
    trimmed = line.strip()
    if not trimmed.startswith(":"):
        raise ValueError("missing ':' start code")
    body = trimmed[1:]
    if len(body) < 10 or len(body) % 2 != 0:
        raise ValueError("invalid Intel HEX record length")
    raw = bytes.fromhex(body)
    byte_count = raw[0]
    if len(raw) != 5 + byte_count:
        raise ValueError("byte count mismatch")
    expected = compute_checksum(raw[:-1])
    if expected != raw[-1]:
        raise ValueError(f"checksum mismatch: expected 0x{expected:02X}, got 0x{raw[-1]:02X}")
    return IntelHexRecord(
        byte_count=byte_count,
        address=(raw[1] << 8) | raw[2],
        record_type=RecordType(raw[3]),
        data=raw[4:-1],
    )


def encode_record(address: int, record_type: RecordType, data: bytes) -> str:
    """Encode an Intel HEX record into a `:`-prefixed uppercase hex line."""
    if len(data) > 255:
        raise ValueError("data length exceeds 255 bytes")
    raw = bytes([len(data), (address >> 8) & 0xFF, address & 0xFF, int(record_type)]) + data
    return ":" + (raw + bytes([compute_checksum(raw)])).hex().upper()
