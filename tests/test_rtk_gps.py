"""Unit tests for RTK-GPS NMEA GGA parser and baseline correction."""

import math

import pytest

from swarm_net.rtk_gps import (
    FixQuality,
    apply_baseline_correction,
    is_rtk_fixed,
    nmea_checksum,
    parse_gga,
)


def _with_cs(payload: str) -> str:
    return f"{payload}*{nmea_checksum(payload):02X}"


def test_parse_gga_rtk_fixed() -> None:
    raw = _with_cs("$GPGGA,123519,4807.038,N,01131.000,E,4,12,0.8,545.4,M,46.9,M,,")
    fix = parse_gga(raw)
    assert fix.quality == FixQuality.RTK_FIXED
    assert fix.satellites == 12
    assert abs(fix.lat_deg - 48.1173) < 1e-4
    assert abs(fix.lon_deg - 11.5166667) < 1e-4
    assert is_rtk_fixed(fix)


def test_parse_gga_bad_checksum_raises() -> None:
    raw = "$GPGGA,123519,4807.038,N,01131.000,E,4,12,0.8,545.4,M,46.9,M,,*00"
    with pytest.raises(ValueError, match="checksum"):
        parse_gga(raw)


def test_apply_baseline_correction() -> None:
    raw = _with_cs("$GNGGA,120000,3955.500,N,03251.000,E,5,09,1.2,900.0,M,0.0,M,,")
    fix = parse_gga(raw)
    assert not is_rtk_fixed(fix)
    corrected = apply_baseline_correction(fix, north_m=10.0, east_m=-5.0, up_m=2.5)
    assert corrected.lat_deg > fix.lat_deg
    assert corrected.lon_deg < fix.lon_deg
    assert corrected.alt_m == pytest.approx(902.5)


@pytest.mark.parametrize(
    "payload",
    [
        "$GPGGA,123519,,,,,0,00,99.99,,,,,,",
        "$GNGGA,,,,,,0,00,99.99,,,,,,",
    ],
)
def test_parse_gga_no_fix_empty_fields(payload: str) -> None:
    fix = parse_gga(_with_cs(payload))
    assert fix.quality == FixQuality.INVALID
    assert math.isnan(fix.lat_deg)
    assert math.isnan(fix.lon_deg)
    assert math.isnan(fix.alt_m)
    assert not is_rtk_fixed(fix)


def test_parse_gga_no_fix_stale_coords_empty_alt() -> None:
    raw = _with_cs("$GPGGA,123519,4807.038,N,01131.000,E,0,00,99.99,,M,,M,,")
    fix = parse_gga(raw)
    assert fix.quality == FixQuality.INVALID
    assert math.isnan(fix.alt_m)
    assert not is_rtk_fixed(fix)


def test_parse_gga_missing_position_with_fix_raises() -> None:
    raw = _with_cs("$GPGGA,123519,,,,,1,08,1.0,100.0,M,0.0,M,,")
    with pytest.raises(ValueError, match="missing position"):
        parse_gga(raw)


@pytest.mark.parametrize(
    ("code", "expected"),
    [
        (6, FixQuality.ESTIMATED),
        (7, FixQuality.MANUAL),
        (8, FixQuality.SIMULATION),
    ],
)
def test_parse_gga_extended_fix_qualities(code: int, expected: FixQuality) -> None:
    raw = _with_cs(
        f"$GPGGA,123519,4807.038,N,01131.000,E,{code},08,1.0,100.0,M,0.0,M,,"
    )
    fix = parse_gga(raw)
    assert fix.quality == expected
    assert not is_rtk_fixed(fix)


def test_apply_baseline_correction_rejects_non_finite() -> None:
    invalid_fix = parse_gga("$GPGGA,123519,,,,,0,00,99.99,,,,,,")
    with pytest.raises(ValueError, match="finite"):
        apply_baseline_correction(invalid_fix, north_m=1.0, east_m=0.5)

    valid_fix = parse_gga(
        _with_cs("$GPGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,,")
    )
    with pytest.raises(ValueError, match="finite"):
        apply_baseline_correction(valid_fix, north_m=math.nan, east_m=0.0)


def test_dm_to_deg_rejects_short_field() -> None:
    from swarm_net.rtk_gps import _dm_to_deg

    with pytest.raises(ValueError, match="Invalid NMEA coordinate"):
        _dm_to_deg("1.5", "N")


def test_is_rtk_fixed_rejects_negative_hdop() -> None:
    from swarm_net.rtk_gps import GgaFix

    fix = GgaFix(
        utc_time="123519",
        lat_deg=41.0,
        lon_deg=29.0,
        quality=FixQuality.RTK_FIXED,
        satellites=12,
        hdop=-0.5,
        alt_m=10.0,
    )
    assert is_rtk_fixed(fix) is False


def test_apply_baseline_correction_rejects_latitude_cosine_below_floor() -> None:
    from swarm_net.rtk_gps import GgaFix

    def corrected(lat_deg: float) -> float:
        fix = GgaFix("t", lat_deg, 0.0, FixQuality.GPS, 8, 1.0, 0.0)
        return apply_baseline_correction(
            fix, north_m=0.0, east_m=1000.0, up_m=0.0
        ).lon_deg

    assert corrected(0.0) == pytest.approx(0.008983152841195215)
    assert corrected(89.999) == pytest.approx(514.6967445471068)
    for lat_deg in (90.0, 91.0):
        with pytest.raises(ValueError, match="latitude cosine must be at least 1e-6"):
            corrected(lat_deg)
