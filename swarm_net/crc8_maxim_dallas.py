"""CRC-8/MAXIM-DOW (0x8C reflected) checksum, streaming updater, and frame verifier."""

CRC8_MAXIM_POLY: int = 0x8C
CRC8_MAXIM_INIT: int = 0x00


class Crc8MaximDallas:
    """Streaming CRC-8/MAXIM-DOW checksum calculator."""

    def __init__(self) -> None:
        self._state: int = CRC8_MAXIM_INIT

    def reset(self) -> None:
        """Reset the internal CRC state to the initial value."""
        self._state = CRC8_MAXIM_INIT

    def update_byte(self, byte: int) -> None:
        """Feed a single byte (0..255) into the reflected 0x8C accumulator."""
        crc = self._state ^ (byte & 0xFF)
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ CRC8_MAXIM_POLY
            else:
                crc >>= 1
        self._state = crc

    def update(self, data: bytes | bytearray | memoryview) -> None:
        """Feed a byte sequence into the CRC-8/MAXIM-DOW accumulator."""
        for byte in data:
            self.update_byte(byte)

    def finalize(self) -> int:
        """Return the current CRC-8/MAXIM-DOW digest."""
        return self._state


def crc8_maxim_dallas(data: bytes | bytearray | memoryview) -> int:
    """Compute the CRC-8/MAXIM-DOW checksum for a byte sequence."""
    hasher = Crc8MaximDallas()
    hasher.update(data)
    return hasher.finalize()


def verify_crc8_maxim_dallas(frame: bytes | bytearray | memoryview) -> bool:
    """Verify a frame whose last byte is its CRC-8/MAXIM-DOW checksum."""
    if len(frame) == 0:
        return False
    return crc8_maxim_dallas(frame[:-1]) == frame[-1]
