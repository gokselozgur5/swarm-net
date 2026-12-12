"""Unit tests for 5.8 GHz VTX channel deconfliction."""

import pytest

from swarm_net.vtx_channel_deconflict import (
    VtxDeconflictConfig,
    allocate_vtx_channels,
    is_channel_conflict_free,
)

RACEBAND = [5658.0, 5695.0, 5732.0, 5769.0, 5806.0, 5843.0, 5880.0, 5917.0]


def test_rejects_empty_band_and_invalid_spacing() -> None:
    with pytest.raises(ValueError, match="empty"):
        allocate_vtx_channels([], 1)
    with pytest.raises(ValueError, match="positive finite"):
        allocate_vtx_channels(RACEBAND, 1, VtxDeconflictConfig(min_spacing_mhz=0.0))


def test_avoids_imd3_and_enforces_spacing() -> None:
    cfg = VtxDeconflictConfig()
    channels = allocate_vtx_channels(RACEBAND, 4, cfg)
    assert len(channels) == 4
    assert is_channel_conflict_free(channels[3], channels[:3], cfg)
    assert not is_channel_conflict_free(5732.0, [5658.0, 5695.0], cfg)


def test_rejects_non_finite_channel_as_free() -> None:
    cfg = VtxDeconflictConfig(min_spacing_mhz=35, imd3_guard_mhz=20)
    assert not is_channel_conflict_free(5740, [5760], cfg)
    assert is_channel_conflict_free(5800, [5760], cfg)
    assert not is_channel_conflict_free(float("nan"), [5760], cfg)
    assert not is_channel_conflict_free(float("inf"), [5760], cfg)
    assert not is_channel_conflict_free(5740, [float("nan")], cfg)


def test_reports_insufficient_channels() -> None:
    with pytest.raises(ValueError, match="Insufficient channels"):
        allocate_vtx_channels(RACEBAND, 8)
