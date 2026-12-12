import math

import pytest

from swarm_net.ubx_nav_pvt_parser import UbxNavPvt, encode_nav_pvt, fletcher8, parse_nav_pvt


def test_fletcher8_known():
    assert fletcher8(b"\x01\x07\x00\x00") == (0x08, 0x19)


def test_roundtrip_nav_pvt():
    nav = UbxNavPvt(
        fix_type=3,
        lat_deg=39.925533,
        lon_deg=32.866287,
        height_m=850.25,
        gspeed_mps=12.34,
    )
    frame = encode_nav_pvt(nav)
    decoded = parse_nav_pvt(frame)
    assert decoded.fix_type == 3
    assert decoded.lat_deg == pytest.approx(nav.lat_deg, abs=1e-6)
    assert decoded.lon_deg == pytest.approx(nav.lon_deg, abs=1e-6)
    assert decoded.height_m == pytest.approx(nav.height_m, abs=1e-3)
    assert decoded.gspeed_mps == pytest.approx(nav.gspeed_mps, abs=1e-3)


def test_rejects_bad_frames():
    frame = bytearray(encode_nav_pvt(UbxNavPvt(3, 0.0, 0.0, 0.0, 0.0)))
    bad_ck = bytearray(frame)
    bad_ck[-1] ^= 0xFF
    with pytest.raises(ValueError, match="checksum"):
        parse_nav_pvt(bytes(bad_ck))

    bad_len = bytearray(frame)
    bad_len[4] = 10
    with pytest.raises(ValueError, match="length"):
        parse_nav_pvt(bytes(bad_len))

    bad_id = bytearray(frame)
    bad_id[2] = 0x02
    with pytest.raises(ValueError, match="class/id"):
        parse_nav_pvt(bytes(bad_id))

    bad_sync = bytearray(frame)
    bad_sync[0] = 0x00
    with pytest.raises(ValueError, match="sync"):
        parse_nav_pvt(bytes(bad_sync))


def test_rejects_non_finite_and_out_of_range_nav():
    base = dict(fix_type=3, lat_deg=0.0, lon_deg=0.0, height_m=0.0, gspeed_mps=0.0)
    for override in (
        {"lat_deg": math.nan},
        {"lon_deg": 181.0},
        {"lat_deg": -90.1},
        {"height_m": math.inf},
    ):
        fields = dict(base)
        fields.update(override)
        with pytest.raises(ValueError, match="UBX field"):
            encode_nav_pvt(UbxNavPvt(**fields))


def test_half_away_from_zero_scaling():
    height = parse_nav_pvt(encode_nav_pvt(UbxNavPvt(3, 0.0, 0.0, 0.0025, 0.0)))
    assert height.height_m == pytest.approx(0.003)
    below = parse_nav_pvt(encode_nav_pvt(UbxNavPvt(3, 0.0, 0.0, -0.0025, 0.0)))
    assert below.height_m == pytest.approx(-0.003)
    speed = parse_nav_pvt(encode_nav_pvt(UbxNavPvt(3, 0.0, 0.0, 0.0, 0.0005)))
    assert speed.gspeed_mps == pytest.approx(0.001)
