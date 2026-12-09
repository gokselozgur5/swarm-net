"""25-byte Futaba S.BUS 16-channel 11-bit RC frame codec."""

from __future__ import annotations

from dataclasses import dataclass

SBUS_FRAME_LEN = 25
SBUS_HEADER = 0x0F
SBUS_FOOTER = 0x00
SBUS_NUM_CHANNELS = 16
SBUS_MAX_CHANNEL = 2047

FLAG_CH17 = 0x01
FLAG_CH18 = 0x02
FLAG_FRAME_LOST = 0x04
FLAG_FAILSAFE = 0x08


@dataclass(frozen=True)
class SbusFrame:
    """Decoded 16-channel S.BUS RC frame with digital and status flags."""

    channels: list[int]
    ch17: bool = False
    ch18: bool = False
    frame_lost: bool = False
    failsafe: bool = False


def decode_sbus(raw: bytes) -> SbusFrame:
    """Decode a 25-byte S.BUS frame into 16 11-bit channels and flags."""
    if len(raw) != SBUS_FRAME_LEN:
        raise ValueError(f"Expected {SBUS_FRAME_LEN} bytes, got {len(raw)}")
    if raw[0] != SBUS_HEADER:
        raise ValueError(f"Invalid S.BUS header: 0x{raw[0]:02x}")
    if raw[SBUS_FRAME_LEN - 1] != SBUS_FOOTER:
        raise ValueError(f"Invalid S.BUS footer: 0x{raw[SBUS_FRAME_LEN - 1]:02x}")
    channels: list[int] = []
    for i in range(SBUS_NUM_CHANNELS):
        bit_offset = i * 11
        b = 1 + bit_offset // 8
        shift = bit_offset % 8
        word = raw[b] | (raw[b + 1] << 8) | ((raw[b + 2] if b + 2 < 23 else 0) << 16)
        channels.append((word >> shift) & 0x07FF)
    flags = raw[23]
    return SbusFrame(
        channels=channels,
        ch17=bool(flags & FLAG_CH17),
        ch18=bool(flags & FLAG_CH18),
        frame_lost=bool(flags & FLAG_FRAME_LOST),
        failsafe=bool(flags & FLAG_FAILSAFE),
    )


def encode_sbus(frame: SbusFrame) -> bytes:
    """Encode an SbusFrame into a 25-byte S.BUS wire frame."""
    if len(frame.channels) != SBUS_NUM_CHANNELS:
        raise ValueError(f"Expected {SBUS_NUM_CHANNELS} channels, got {len(frame.channels)}")
    out = bytearray(SBUS_FRAME_LEN)
    out[0] = SBUS_HEADER
    for i, val in enumerate(frame.channels):
        if not (0 <= val <= SBUS_MAX_CHANNEL):
            raise ValueError(f"Channel {i} out of range [0, {SBUS_MAX_CHANNEL}]: {val}")
        bit_offset = i * 11
        b = 1 + bit_offset // 8
        shift = bit_offset % 8
        shifted = val << shift
        out[b] |= shifted & 0xFF
        out[b + 1] |= (shifted >> 8) & 0xFF
        if b + 2 < 23:
            out[b + 2] |= (shifted >> 16) & 0xFF
    flags = 0
    if frame.ch17:
        flags |= FLAG_CH17
    if frame.ch18:
        flags |= FLAG_CH18
    if frame.frame_lost:
        flags |= FLAG_FRAME_LOST
    if frame.failsafe:
        flags |= FLAG_FAILSAFE
    out[23] = flags
    out[24] = SBUS_FOOTER
    return bytes(out)
