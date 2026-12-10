"""Motorola S-record (S0/S1/S2/S3/S7/S8/S9) parser and encoder."""

from dataclasses import dataclass
from enum import Enum


class SrecType(str, Enum):
    S0 = "S0"
    S1 = "S1"
    S2 = "S2"
    S3 = "S3"
    S7 = "S7"
    S8 = "S8"
    S9 = "S9"

    @property
    def addr_len(self) -> int:
        if self in (SrecType.S0, SrecType.S1, SrecType.S9):
            return 2
        if self in (SrecType.S2, SrecType.S8):
            return 3
        return 4


@dataclass(frozen=True)
class SrecRecord:
    record_type: SrecType
    address: int
    data: bytes


class SrecError(ValueError):
    pass


def compute_srec_checksum(data: bytes) -> int:
    return (~sum(data)) & 0xFF


def parse_srec_line(line: str) -> SrecRecord:
    s = line.strip()
    if not s.startswith("S") or len(s) < 4:
        raise SrecError("missing_start")
    try:
        rec_type = SrecType(s[:2])
    except ValueError as exc:
        raise SrecError("invalid_type") from exc
    if len(s[2:]) % 2 != 0:
        raise SrecError("length_mismatch")
    try:
        raw = bytes.fromhex(s[2:])
    except ValueError as exc:
        raise SrecError("invalid_hex") from exc
    count = raw[0]
    addr_len = rec_type.addr_len
    if len(raw) != count + 1 or count < addr_len + 1:
        raise SrecError("length_mismatch")
    if raw[-1] != compute_srec_checksum(raw[:-1]):
        raise SrecError("bad_checksum")
    address = int.from_bytes(raw[1 : 1 + addr_len], "big")
    return SrecRecord(rec_type, address, raw[1 + addr_len : -1])


def format_srec_line(record: SrecRecord) -> str:
    addr_len = record.record_type.addr_len
    count = addr_len + len(record.data) + 1
    body = bytes([count]) + record.address.to_bytes(addr_len, "big") + record.data
    csum = compute_srec_checksum(body)
    return f"{record.record_type.value}{(body + bytes([csum])).hex().upper()}"
