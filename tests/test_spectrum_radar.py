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
    score_channel,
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


def test_estimate_noise_floor_drops_ulp_past_integer() -> None:
    powers = [float(i) for i in range(11)]
    assert estimate_noise_floor(powers, 0.1 + 0.1 + 0.1) == 3.0
    assert estimate_noise_floor(powers, 0.3) == 3.0
    assert estimate_noise_floor(powers, 0.1) == 1.0
    assert estimate_noise_floor(powers, 0.25) == 2.5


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


def test_waterfall_ingestion_ranks_cleanest_channels() -> None:
    channels = (
        ChannelBand(1, 2_401_500_000.0, 2_000_000.0),
        ChannelBand(2, 2_405_000_000.0, 2_000_000.0),
        ChannelBand(3, 2_408_500_000.0, 2_000_000.0),
    )
    cfg = RadarConfig(window_frames=4, interference_margin_db=10.0, wideband_min_hz=3_000_000.0)
    radar = SpectrumRadar(channels, cfg)
    f1 = SpectrumFrame(1.0, 2_400_000_000.0, 1_000_000.0, (-50.0, -52.0, -95.0, -95.0, -95.0, -95.0, -95.0, -95.0, -95.0, -95.0))
    f2 = SpectrumFrame(2.0, 2_400_000_000.0, 1_000_000.0, (-50.0, -95.0, -95.0, -95.0, -58.0, -95.0, -95.0, -95.0, -95.0, -95.0))
    radar.ingest(f1)
    snap = radar.ingest(f2)
    assert snap.dominant_threat == "narrowband"
    ranked = radar.cleanest_channels()
    assert [c.channel_id for c in ranked] == [3, 2, 1]
    assert ranked[0].clean_score == 1.0 and ranked[0].jammed is False
    assert ranked[-1].jammed is True
    assert len(radar.waterfall_profile()) == 10


@pytest.mark.parametrize(
    ("value_or_values", "window_frames", "expected"),
    [
        ((0.1,) * 10, 10, (0.1,)),
        ((3.7,) * 10, 10, (3.7,)),
        ((0.1,), 1, (0.1,)),
        ((0.1, 0.2), 2, (0.15000000000000002,)),
    ],
)
def test_waterfall_profile_reports_equal_bin_power(
    value_or_values: tuple[float, ...], window_frames: int, expected: tuple[float, ...]
) -> None:
    channels = (ChannelBand(1, 2_400_500_000.0, 1_000_000.0),)
    radar = SpectrumRadar(channels, RadarConfig(window_frames=window_frames))
    for k, value in enumerate(value_or_values):
        radar.ingest(
            SpectrumFrame(
                timestamp_s=float(k),
                start_freq_hz=2_400_000_000.0,
                bin_width_hz=1_000_000.0,
                powers_dbm=(value,),
            )
        )
    assert radar.waterfall_profile() == expected


def test_validation_and_grid_mismatch_errors() -> None:
    with pytest.raises(ValueError):
        RadarConfig(window_frames=0)
    with pytest.raises(ValueError):
        SpectrumRadar(())
    radar = SpectrumRadar((ChannelBand(1, 2_401_000_000.0, 1_000_000.0),))
    radar.ingest(SpectrumFrame(1.0, 2_400_000_000.0, 1_000_000.0, (-95.0, -95.0, -95.0)))
    with pytest.raises(ValueError):
        radar.ingest(SpectrumFrame(2.0, 2_400_000_000.0, 2_000_000.0, (-95.0, -95.0, -95.0)))
    with pytest.raises(ValueError):
        radar.ingest(SpectrumFrame(2.0, 2_400_000_000.0, 1_000_000.0, (-95.0, -95.0)))


def test_spectrum_radar_rejects_non_finite_helper_inputs() -> None:
    with pytest.raises(ValueError):
        estimate_noise_floor([-95.0, float("nan")])
    with pytest.raises(ValueError):
        estimate_noise_mad_db([-95.0, float("inf")])
    with pytest.raises(ValueError):
        classify_jammer_span(float("nan"), 10_000_000.0)
    with pytest.raises(ValueError):
        classify_jammer_span(1_000_000.0, float("inf"))


@pytest.mark.parametrize(
    ("powers_dbm", "expected_mean_dbm"),
    [
        ((0.1,) * 10, 0.1),
        ((3.7,) * 10, 3.7),
        ((0.1,), 0.1),
        ((0.1, 0.2), 0.15000000000000002),
    ],
)
def test_span_mean_reports_equal_bin_power(
    powers_dbm: tuple[float, ...], expected_mean_dbm: float
) -> None:
    frame = SpectrumFrame(
        timestamp_s=0.0,
        start_freq_hz=2_400_000_000.0,
        bin_width_hz=1_000_000.0,
        powers_dbm=powers_dbm,
    )
    spans = detect_interference_spans(frame, noise_floor_dbm=-100.0)
    assert len(spans) == 1
    assert spans[0].mean_dbm == expected_mean_dbm


def test_detect_interference_spans_rejects_non_finite_margin() -> None:
    frame = SpectrumFrame(0.0, 2.4e9, 1e6, (-50.0, -90.0))
    spans = detect_interference_spans(frame, -80.0, RadarConfig())
    assert len(spans) == 1
    assert spans[0].kind == "wideband"
    assert spans[0].peak_dbm == -50.0
    assert spans[0].bin_count == 1
    with pytest.raises(ValueError):
        detect_interference_spans(
            frame,
            -80.0,
            RadarConfig(interference_margin_db=float("nan")),
        )


def test_detect_interference_spans_rejects_non_finite_noise_floor() -> None:
    frame = SpectrumFrame(0.0, 2.4e9, 1e6, (-50.0, -90.0))
    spans = detect_interference_spans(frame, -80.0, RadarConfig())
    assert len(spans) == 1
    assert spans[0].kind == "wideband"
    assert spans[0].peak_dbm == -50.0
    assert spans[0].bin_count == 1
    with pytest.raises(ValueError):
        detect_interference_spans(frame, float("nan"), RadarConfig())


def test_classify_jammer_span_rejects_non_finite_wideband_min() -> None:
    assert classify_jammer_span(6e6, 20e6, RadarConfig()) == "wideband"
    with pytest.raises(ValueError):
        classify_jammer_span(6e6, 20e6, RadarConfig(wideband_min_hz=float("nan")))


def test_score_channel_rejects_non_finite_persistence() -> None:
    frame = SpectrumFrame(0.0, 2.4e9, 1e6, (-90.0,))
    band = ChannelBand(1, 2.4e9 + 0.5e6, 1e6)
    scored = score_channel(band, frame, -80.0, 0.0)
    assert scored.clean_score == 1.0
    with pytest.raises(ValueError):
        score_channel(band, frame, -80.0, float("nan"))


def test_score_channel_rejects_non_finite_noise_floor() -> None:
    frame = SpectrumFrame(0.0, 2.4e9, 1e6, (-50.0,))
    band = ChannelBand(1, 2.4e9 + 0.5e6, 1e6)
    scored = score_channel(band, frame, -80.0, 0.0)
    assert scored.jammed is True
    with pytest.raises(ValueError):
        score_channel(band, frame, float("nan"), 0.0)


def test_cleanest_channels_rejects_non_finite_limit() -> None:
    band = ChannelBand(1, 2.4e9 + 0.5e6, 1e6)
    radar = SpectrumRadar((band,))
    radar.ingest(SpectrumFrame(0.0, 2.4e9, 1e6, (-90.0,)))
    ranked = radar.cleanest_channels(1)
    assert [score.channel_id for score in ranked] == [1]
    with pytest.raises(ValueError):
        radar.cleanest_channels(float("nan"))


def test_ingest_rejects_start_frequency_inside_grid_slop() -> None:
    channels = (ChannelBand(1, 1e9, 1e6),)

    def frame(freq: float) -> SpectrumFrame:
        return SpectrumFrame(0.0, freq, 1e6, (-90.0,))

    radar = SpectrumRadar(channels)
    snap = radar.ingest(frame(1e9))
    again = radar.ingest(frame(1e9))
    assert snap.noise_floor_dbm == -90.0
    assert snap.dominant_threat == "none"
    assert snap.spans == ()
    assert again.noise_floor_dbm == -90.0
    assert again.dominant_threat == "none"

    radar = SpectrumRadar(channels)
    radar.ingest(frame(1e9))
    with pytest.raises(ValueError, match="start frequency must match the waterfall grid"):
        radar.ingest(frame(1000000001.0))

    radar = SpectrumRadar(channels)
    radar.ingest(frame(1e9))
    with pytest.raises(
        ValueError, match="frame frequency grid mismatches waterfall window"
    ):
        radar.ingest(frame(1000000001.0000001))


def test_ingest_rejects_bin_width_inside_grid_slop() -> None:
    channels = (ChannelBand(1, 1e9, 1e6),)

    def frame(width: float) -> SpectrumFrame:
        return SpectrumFrame(0.0, 1e9, width, (-90.0,))

    radar = SpectrumRadar(channels)
    snap = radar.ingest(frame(1e6))
    again = radar.ingest(frame(1e6))
    assert snap.noise_floor_dbm == -90.0 and snap.dominant_threat == "none" and snap.spans == ()
    assert again.noise_floor_dbm == -90.0 and again.dominant_threat == "none"

    radar = SpectrumRadar(channels)
    radar.ingest(frame(1e6))
    with pytest.raises(ValueError, match="bin width must match the waterfall grid"):
        radar.ingest(frame(1000000.0009999999))

    radar = SpectrumRadar(channels)
    radar.ingest(frame(1e6))
    with pytest.raises(
        ValueError, match="frame frequency grid mismatches waterfall window"
    ):
        radar.ingest(frame(1000000.001))
