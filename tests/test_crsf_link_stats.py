"""Unit tests for CRSF/ELRS link-statistics parser and RF link quality scorer."""

import pytest

from swarm_net.crsf_link_stats import CrsfLinkConfig, CrsfLinkStats


def test_roundtrip_and_scoring() -> None:
    raw = bytes([75, 82, 98, 6, 0, 2, 3, 80, 95, 5])
    stats = CrsfLinkStats.unpack(raw)
    assert stats.best_uplink_rssi_dbm() == -75
    assert stats.pack() == raw
    cfg = CrsfLinkConfig()
    assert not stats.is_failsafe_risk(cfg)
    assert stats.failsafe_margin_db(cfg) == 30
    assert stats.link_quality_score(cfg) > 0.8


def test_guards_and_failsafe_risk() -> None:
    with pytest.raises(ValueError, match="10-byte"):
        CrsfLinkStats.unpack(b"\x00" * 9)
    with pytest.raises(ValueError, match="Link quality"):
        CrsfLinkStats.unpack(bytes([70, 70, 101, 0, 0, 0, 0, 70, 100, 0]))
    with pytest.raises(ValueError, match="Active antenna"):
        CrsfLinkStats.unpack(bytes([70, 70, 100, 0, 2, 0, 0, 70, 100, 0]))
    weak = CrsfLinkStats.unpack(bytes([110, 108, 40, 244, 1, 1, 1, 105, 50, 246]))
    cfg = CrsfLinkConfig()
    assert weak.is_failsafe_risk(cfg)
    assert weak.failsafe_margin_db(cfg) == -3


def test_non_finite_uplink_snr_raises() -> None:
    stats = CrsfLinkStats(-40, 0, 100, float("nan"), 0, 0, 0, 0, 0, 0)
    with pytest.raises(ValueError, match="uplink_snr_db must be finite"):
        stats.is_failsafe_risk(CrsfLinkConfig())


def test_non_finite_uplink_lq_raises() -> None:
    stats = CrsfLinkStats(-40, 0, float("nan"), 5, 0, 0, 0, 0, 0, 0)
    with pytest.raises(ValueError, match="uplink_lq must be finite"):
        stats.is_failsafe_risk(CrsfLinkConfig())


def test_non_finite_uplink_rssi_raises() -> None:
    stats = CrsfLinkStats(float("nan"), float("nan"), 100, 5, 0, 0, 0, 0, 0, 0)
    with pytest.raises(ValueError, match="uplink RSSI must be finite"):
        stats.is_failsafe_risk(CrsfLinkConfig())


def test_non_finite_failsafe_rssi_threshold_raises() -> None:
    stats = CrsfLinkStats(-120, -120, 100, 5, 0, 0, 0, -40, 100, 0)
    assert stats.is_failsafe_risk(CrsfLinkConfig())
    with pytest.raises(ValueError, match="failsafe threshold must be finite"):
        stats.is_failsafe_risk(CrsfLinkConfig(failsafe_rssi_dbm=float("nan")))


def test_non_finite_failsafe_snr_floor_raises() -> None:
    stats = CrsfLinkStats(-40, -40, 100, 5, 0, 0, 0, -40, 100, 0)
    assert stats.link_quality_score(CrsfLinkConfig()) == pytest.approx(0.95)
    with pytest.raises(ValueError, match="failsafe_snr_db must be finite"):
        stats.link_quality_score(CrsfLinkConfig(failsafe_snr_db=float("nan")))


def test_non_finite_failsafe_rssi_floor_raises() -> None:
    stats = CrsfLinkStats(-90, -90, 100, 5, 0, 0, 0, -40, 100, 0)
    assert stats.link_quality_score(CrsfLinkConfig()) == pytest.approx(0.7318181818181818)
    with pytest.raises(ValueError, match="failsafe_rssi_dbm must be finite"):
        stats.link_quality_score(CrsfLinkConfig(failsafe_rssi_dbm=float("nan")))
