"""RFC 1055 Serial Line IP (SLIP) byte-stuffing packet framer and unframer."""

from dataclasses import dataclass

SLIP_END = 0xC0
SLIP_ESC = 0xDB
SLIP_ESC_END = 0xDC
SLIP_ESC_ESC = 0xDD


class SlipError(ValueError):
    """Raised when a SLIP frame contains malformed escape sequences."""


@dataclass(frozen=True)
class SlipConfig:
    """Configuration for SLIP packet framing."""

    leading_end: bool = True
    trailing_end: bool = True


def decode_escape_byte(byte: int) -> int:
    """Map an escaped byte following SLIP_ESC to its unescaped value."""
    if byte == SLIP_ESC_END:
        return SLIP_END
    if byte == SLIP_ESC_ESC:
        return SLIP_ESC
    raise SlipError(f"invalid SLIP escape byte: 0x{byte:02x}")


def encode_slip(payload: bytes, config: SlipConfig = SlipConfig()) -> bytes:
    """Frame a payload using RFC 1055 SLIP byte stuffing."""
    out = bytearray()
    if config.leading_end:
        out.append(SLIP_END)
    for byte in payload:
        if byte == SLIP_END:
            out.extend((SLIP_ESC, SLIP_ESC_END))
        elif byte == SLIP_ESC:
            out.extend((SLIP_ESC, SLIP_ESC_ESC))
        else:
            out.append(byte)
    if config.trailing_end:
        out.append(SLIP_END)
    return bytes(out)


def decode_slip(frame: bytes) -> bytes:
    """Unframe a single SLIP-encoded buffer into its raw payload bytes."""
    out = bytearray()
    escaped = False
    for byte in frame:
        if escaped:
            out.append(decode_escape_byte(byte))
            escaped = False
        elif byte == SLIP_ESC:
            escaped = True
        elif byte != SLIP_END:
            out.append(byte)
    if escaped:
        raise SlipError("trailing SLIP escape byte")
    return bytes(out)
