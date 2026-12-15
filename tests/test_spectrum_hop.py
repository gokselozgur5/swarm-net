"""Unit tests for cognitive FHSS spectrum sensing and channel hopping."""

import math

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


@pytest.mark.parametrize("bad_noise", [math.nan, float("-inf"), float("inf")])
def test_sense_rejects_non_finite_noise_dbm(bad_noise: float) -> None:
    cfg = SpectrumConfig(channels=(1, 6, 11), jam_rssi_threshold_dbm=-65.0)
    hopper = SpectrumHopper(cfg)
    hopper.sense(1, noise_dbm=-40.0)
    assert hopper.is_jammed(1)
    with pytest.raises(ValueError, match="noise_dbm"):
        hopper.sense(1, noise_dbm=bad_noise)
    assert hopper.is_jammed(1)
    for _ in range(5):
        hopper.sense(1, noise_dbm=-30.0)
    assert hopper.is_jammed(1)
    assert hopper.healthy_channels() == [6, 11]


def test_sense_rejects_non_finite_jam_rssi_threshold() -> None:
    loud = SpectrumHopper()
    metric = loud.sense(1, noise_dbm=-40.0, loss_rate=0.0)
    assert metric.jammed is True
    hopper = SpectrumHopper(SpectrumConfig(jam_rssi_threshold_dbm=float("nan")))
    with pytest.raises(ValueError):
        hopper.sense(1, noise_dbm=-40.0, loss_rate=0.0)


def test_sense_rejects_non_finite_jam_loss_threshold() -> None:
    loud = SpectrumHopper()
    metric = loud.sense(1, noise_dbm=-90.0, loss_rate=0.5)
    assert metric.jammed is True
    hopper = SpectrumHopper(SpectrumConfig(jam_loss_threshold=float("nan")))
    with pytest.raises(ValueError):
        hopper.sense(1, noise_dbm=-90.0, loss_rate=0.5)


def test_equal_loss_rate_stays_exact() -> None:
    cfg = SpectrumConfig(ema_alpha=0.3, channels=(1,))

    hopper = SpectrumHopper(cfg)
    for _ in range(10):
        metric = hopper.sense(1, noise_dbm=-90.0, loss_rate=0.1)
    assert metric.loss_rate == 0.1

    hopper = SpectrumHopper(cfg)
    for _ in range(10):
        metric = hopper.sense(1, noise_dbm=-90.0, loss_rate=0.5)
    assert metric.loss_rate == 0.5

    hopper = SpectrumHopper(cfg)
    metric = hopper.sense(1, noise_dbm=-90.0, loss_rate=0.1)
    assert metric.loss_rate == 0.1

    hopper = SpectrumHopper(cfg)
    hopper.sense(1, noise_dbm=-90.0, loss_rate=0.1)
    metric = hopper.sense(1, noise_dbm=-90.0, loss_rate=0.2)
    assert metric.loss_rate == 0.13


def test_equal_noise_stays_exact() -> None:
    cfg = SpectrumConfig(ema_alpha=0.3, channels=(1,), jam_rssi_threshold_dbm=50.0)

    hopper = SpectrumHopper(cfg)
    for _ in range(10):
        metric = hopper.sense(1, noise_dbm=0.1, loss_rate=0.0)
    assert metric.noise_dbm == 0.1

    hopper = SpectrumHopper(cfg)
    for _ in range(10):
        metric = hopper.sense(1, noise_dbm=-90.0, loss_rate=0.0)
    assert metric.noise_dbm == -90.0

    hopper = SpectrumHopper(cfg)
    metric = hopper.sense(1, noise_dbm=0.1, loss_rate=0.0)
    assert metric.noise_dbm == 0.1

    hopper = SpectrumHopper(cfg)
    hopper.sense(1, noise_dbm=0.1, loss_rate=0.0)
    metric = hopper.sense(1, noise_dbm=0.2, loss_rate=0.0)
    assert metric.noise_dbm == 0.13
