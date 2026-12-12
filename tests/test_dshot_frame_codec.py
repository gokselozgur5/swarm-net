"""Unit tests for 16-bit DShot frame encoder, decoder, and CRC verifier."""

import math
import pytest

from swarm_net.dshot_frame_codec import (
    decode_dshot_frame,
    encode_dshot_frame,
    encode_normalized_throttle,
)


@pytest.mark.parametrize("throttle,telemetry", [(0, False), (48, True), (1046, False), (2047, True)])
def test_roundtrip_valid_frames(throttle: int, telemetry: bool) -> None:
    raw = encode_dshot_frame(throttle, telemetry)
    decoded = decode_dshot_frame(raw)
    assert decoded.throttle == throttle
    assert decoded.telemetry is telemetry
    assert decoded.crc == (raw & 0x0F)


def test_rejects_out_of_range_throttle() -> None:
    with pytest.raises(ValueError, match="throttle"):
        encode_dshot_frame(2048)
    with pytest.raises(ValueError, match="throttle"):
        encode_dshot_frame(-1)
    with pytest.raises(ValueError, match="normalized"):
        encode_normalized_throttle(1.01)
    with pytest.raises(ValueError, match="normalized"):
        encode_normalized_throttle(math.nan)


def test_rejects_corrupted_crc() -> None:
    raw = encode_dshot_frame(1000, True)
    with pytest.raises(ValueError, match="CRC mismatch"):
        decode_dshot_frame(raw ^ 0x0001)


def test_normalized_throttle_mapping() -> None:
    assert decode_dshot_frame(encode_normalized_throttle(0.0)).throttle == 0
    assert decode_dshot_frame(encode_normalized_throttle(1.0)).throttle == 2047
    # 2.5 is halfway; banker's round yields 2, half away from zero yields 3.
    half = 2.5 / (2047 - 48)
    assert decode_dshot_frame(encode_normalized_throttle(half)).throttle == 51
