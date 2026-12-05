"""Unit tests for passive RF spectrum waterfall and interference classifier."""

import math
import pytest

from swarm_net.spectrum_radar import (
    ChannelBand,
    RadarConfig,
    SpectrumFrame,
    SpectrumRadar,
    classify_jammer_span,
    detect_interference_spans,
    estimate_noise_floor,
    estimate_noise_mad_db,
)


def test_noise_floor_and_mad_ignore_outliers() -> None:
    bins = (-95.0, -94.0, -96.0, -95.0, -93.0, -40.0, -35.0)
    floor = estimate_noise_floor(bins, quantile=0.25)
    mad = estimate_noise_mad_db(bins)
    assert -96.0 <= floor <= -94.0
    assert mad > 0.0
    with pytest.raises(ValueError):
        estimate_noise_floor(())
    with pytest.raises(ValueError):
        estimate_noise_floor(bins, quantile=0.95)


def test_narrowband_vs_wideband_span_detection() -> None:
    cfg = RadarConfig(interference_margin_db=10.0, wideband_min_hz=4_000_000.0)
    powers = (-95.0, -95.0, -60.0, -95.0, -95.0, -55.0, -54.0, -56.0, -55.0, -57.0, -95.0)
    frame = SpectrumFrame(
        timestamp_s=1.0,
        start_freq_hz=2_400_000_000.0,
        bin_width_hz=1_000_000.0,
        powers_dbm=powers,
    )
    floor = estimate_noise_floor(powers, cfg.noise_quantile)
    spans = detect_interference_spans(frame, floor, cfg)
    assert len(spans) == 2
    assert spans[0].kind == "narrowband"
    assert spans[0].bin_count == 1
    assert spans[1].kind == "wideband"
    assert math.isclose(spans[1].bandwidth_hz, 5_000_000.0)
    assert classify_jammer_span(1_000_000.0, 20_000_000.0, cfg) == "narrowband"
