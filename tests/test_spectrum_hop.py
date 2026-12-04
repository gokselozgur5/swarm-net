"""Unit tests for cognitive FHSS spectrum sensing and channel hopping."""

import pytest

from swarm_net.spectrum_hop import SpectrumConfig, SpectrumHopper


def test_deterministic_fhss_sequence() -> None:
    cfg = SpectrumConfig(channels=(1, 6, 11), seed="alpha")
    h1 = SpectrumHopper(cfg)
    h2 = SpectrumHopper(cfg)
    seq1 = [h1.next_channel() for _ in range(10)]
    seq2 = [h2.next_channel() for _ in range(10)]
    assert seq1 == seq2
    assert all(ch in cfg.channels for ch in seq1)


def test_jam_detection_avoids_jammed_channels() -> None:
    cfg = SpectrumConfig(channels=(1, 6, 11), jam_rssi_threshold_dbm=-65.0)
    hopper = SpectrumHopper(cfg)
    hopper.sense(1, noise_dbm=-50.0, loss_rate=0.1)
    hopper.sense(6, noise_dbm=-55.0, loss_rate=0.6)
    assert hopper.is_jammed(1)
    assert hopper.is_jammed(6)
    assert hopper.healthy_channels() == [11]
    assert [hopper.next_channel(slot=i) for i in range(5)] == [11] * 5


def test_all_jammed_falls_back_to_lowest_noise() -> None:
    cfg = SpectrumConfig(channels=(36, 40), jam_rssi_threshold_dbm=-70.0)
    hopper = SpectrumHopper(cfg)
    hopper.sense(36, noise_dbm=-40.0)
    hopper.sense(40, noise_dbm=-60.0)
    assert hopper.next_channel() == 40
    hopper.reset_channel(36)
    assert not hopper.is_jammed(36)


def test_validation_errors() -> None:
    with pytest.raises(ValueError):
        SpectrumConfig(channels=())
    hopper = SpectrumHopper()
    with pytest.raises(ValueError):
        hopper.sense(999, noise_dbm=-80.0)
