"""Unit tests for swarm_net.geohash_bbox_codec."""

import math
import pytest

from swarm_net.geohash_bbox_codec import MAX_PRECISION, GeohashBbox, decode, encode


def test_roundtrip_known_coordinate() -> None:
    gh = encode(37.7749, -122.4194, precision=8)
    assert gh == "9q8yyk8y"
    bbox = decode(gh)
    assert isinstance(bbox, GeohashBbox)
    assert abs(bbox.lat - 37.7749) <= bbox.lat_err
    assert abs(bbox.lon - (-122.4194)) <= bbox.lon_err


def test_case_insensitive_decode() -> None:
    assert decode("9Q8YYK8Y") == decode("9q8yyk8y")


@pytest.mark.parametrize(
    "lat,lon,precision",
    [
        (math.nan, 0.0, 5),
        (0.0, math.inf, 5),
        (-90.1, 0.0, 5),
        (0.0, 180.1, 5),
        (0.0, 0.0, 0),
        (0.0, 0.0, MAX_PRECISION + 1),
    ],
)
def test_encode_rejects_invalid_inputs(lat: float, lon: float, precision: int) -> None:
    with pytest.raises(ValueError):
        encode(lat, lon, precision)


@pytest.mark.parametrize("bad_hash", ["", "9q8ya", "9q8y!"])
def test_decode_rejects_invalid_hashes(bad_hash: str) -> None:
    with pytest.raises(ValueError):
        decode(bad_hash)
