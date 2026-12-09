"""DroneCAN/UAVCAN v0 CRC-16/CCITT-FALSE and tail-byte frame codec."""

from dataclasses import dataclass

MAX_TRANSFER_ID = 31


@dataclass(frozen=True)
class TailByte:
    """Decoded DroneCAN v0 tail byte."""

    start_of_transfer: bool
    end_of_transfer: bool
    toggle: bool
    transfer_id: int

    def pack(self) -> int:
        """Pack SOT, EOT, Toggle, and 5-bit Transfer-ID into one byte."""
        validate_transfer_id(self.transfer_id)
        return (
            (int(self.start_of_transfer) << 7)
            | (int(self.end_of_transfer) << 6)
            | (int(self.toggle) << 5)
            | (self.transfer_id & MAX_TRANSFER_ID)
        )

    @classmethod
    def unpack(cls, byte: int) -> "TailByte":
        """Unpack a raw tail byte into its DroneCAN v0 fields."""
        return cls(
            start_of_transfer=bool(byte & 0x80),
            end_of_transfer=bool(byte & 0x40),
            toggle=bool(byte & 0x20),
            transfer_id=byte & MAX_TRANSFER_ID,
        )


def validate_transfer_id(transfer_id: int) -> None:
    """Validate that transfer_id fits in 5 bits (0..=31)."""
    if not 0 <= transfer_id <= MAX_TRANSFER_ID:
        raise ValueError(f"transfer_id {transfer_id} must be in 0..=31")


def crc16_ccitt_false(data: bytes) -> int:
    """Compute DroneCAN/UAVCAN v0 CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def encode_transfer(payload: bytes, transfer_id: int) -> list[bytes]:
    """Encode payload into DroneCAN v0 CAN frames with tail bytes."""
    validate_transfer_id(transfer_id)
    if len(payload) <= 7:
        tail = TailByte(True, True, False, transfer_id).pack()
        return [payload + bytes([tail])]
    crc = crc16_ccitt_false(payload)
    stream = crc.to_bytes(2, "little") + payload
    chunks = [stream[i : i + 7] for i in range(0, len(stream), 7)]
    total = len(chunks)
    return [
        chunk + bytes([TailByte(idx == 0, idx + 1 == total, idx % 2 == 1, transfer_id).pack()])
        for idx, chunk in enumerate(chunks)
    ]


def decode_transfer(frames: list[bytes]) -> tuple[bytes, int]:
    """Decode and validate a sequence of DroneCAN v0 frames."""
    if not frames:
        raise ValueError("frames must not be empty")
    stream = bytearray()
    expected_toggle = False
    expected_tid: int | None = None
    saw_eot = False
    for idx, frame in enumerate(frames):
        if not frame:
            raise ValueError("frame must not be empty")
        tail = TailByte.unpack(frame[-1])
        if idx == 0:
            if not tail.start_of_transfer:
                raise ValueError("missing start-of-transfer frame")
            expected_tid = tail.transfer_id
        elif tail.transfer_id != expected_tid:
            raise ValueError(f"transfer_id mismatch: expected {expected_tid}, got {tail.transfer_id}")
        if tail.toggle != expected_toggle:
            raise ValueError(f"toggle mismatch: expected {expected_toggle}, got {tail.toggle}")
        stream.extend(frame[:-1])
        expected_toggle = not expected_toggle
        if tail.end_of_transfer:
            saw_eot = True
            break
    if not saw_eot or expected_tid is None:
        raise ValueError("missing end-of-transfer frame")
    if len(frames) == 1:
        return bytes(stream), expected_tid
    if len(stream) < 2:
        raise ValueError("multi-frame transfer too short for CRC")
    rx_crc = int.from_bytes(stream[:2], "little")
    payload = bytes(stream[2:])
    calc_crc = crc16_ccitt_false(payload)
    if rx_crc != calc_crc:
        raise ValueError(f"crc mismatch: expected 0x{calc_crc:04x}, got 0x{rx_crc:04x}")
    return payload, expected_tid
