"""Unit tests for RFC 1950 Adler-32 rolling hash and block combine."""

import pytest

from swarm_net.adler32_rolling_hash import Adler32RollingHash, adler32, combine


def test_rejects_zero_window_size() -> None:
    with pytest.raises(ValueError):
        Adler32RollingHash(0)


def test_rfc1950_known_vectors() -> None:
    assert adler32(b"") == 1
    assert adler32(b"Wikipedia") == 0x11E60398


def test_rolling_slide_matches_oneshot() -> None:
    data = b"uav-firmware-delta-sync-block"
    win = 6
    rolling = Adler32RollingHash(win)
    rolling.update(data[:win])
    assert rolling.digest() == adler32(data[:win])

    for i in range(win, len(data)):
        rolled = rolling.slide(data[i - win], data[i])
        assert rolled == adler32(data[i - win + 1 : i + 1])


def test_combine_matches_concatenation() -> None:
    a = b"telemetry-part-1:"
    b = b"telemetry-part-2"
    assert combine(adler32(a), adler32(b), len(b)) == adler32(a + b)
