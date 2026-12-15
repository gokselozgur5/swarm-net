"""Passive RF spectrum waterfall and interference classifier."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class RadarConfig:
    """Configuration parameters for waterfall noise and jammer analysis."""

    window_frames: int = 8
    noise_quantile: float = 0.25
    interference_margin_db: float = 8.0
    wideband_min_hz: float = 5_000_000.0
    wideband_duty_ratio: float = 0.35
    persistence_penalty: float = 0.4

    def __post_init__(self) -> None:
        if self.window_frames < 1:
            raise ValueError("window_frames must be >= 1")
        if not 0.0 < self.noise_quantile <= 0.9:
            raise ValueError("noise_quantile must be in (0, 0.9]")
        if self.interference_margin_db <= 0.0:
            raise ValueError("interference_margin_db must be positive")
        if self.wideband_min_hz <= 0.0:
            raise ValueError("wideband_min_hz must be positive")
        if not 0.0 < self.wideband_duty_ratio <= 1.0:
            raise ValueError("wideband_duty_ratio must be in (0, 1]")
        if not 0.0 <= self.persistence_penalty <= 1.0:
            raise ValueError("persistence_penalty must be in [0, 1]")


@dataclass(frozen=True)
class SpectrumFrame:
    """Single passive RF spectrum sweep frame in dBm per frequency bin."""

    timestamp_s: float
    start_freq_hz: float
    bin_width_hz: float
    powers_dbm: tuple[float, ...]

    def __post_init__(self) -> None:
        if self.start_freq_hz <= 0.0 or self.bin_width_hz <= 0.0:
            raise ValueError("start_freq_hz and bin_width_hz must be positive")
        if not self.powers_dbm or not all(math.isfinite(p) for p in self.powers_dbm):
            raise ValueError("powers_dbm must be non-empty and finite")


@dataclass(frozen=True)
class InterferenceSpan:
    """Detected contiguous RF interference band and jammer class."""

    kind: str
    start_freq_hz: float
    end_freq_hz: float
    bandwidth_hz: float
    peak_dbm: float
    mean_dbm: float
    bin_count: int


@dataclass(frozen=True)
class ChannelBand:
    """Candidate communication channel frequency bounds."""

    channel_id: int
    center_freq_hz: float
    bandwidth_hz: float

    def __post_init__(self) -> None:
        if self.center_freq_hz <= 0.0 or self.bandwidth_hz <= 0.0:
            raise ValueError("center_freq_hz and bandwidth_hz must be positive")


@dataclass(frozen=True)
class ChannelScore:
    """Cleanliness evaluation for a candidate communication channel."""

    channel_id: int
    center_freq_hz: float
    bandwidth_hz: float
    clean_score: float
    peak_dbm: float
    occupancy_ratio: float
    jammed: bool


@dataclass(frozen=True)
class RadarSnapshot:
    """Aggregated waterfall classification and channel ranking snapshot."""

    timestamp_s: float
    noise_floor_dbm: float
    spans: tuple[InterferenceSpan, ...]
    channel_scores: tuple[ChannelScore, ...]
    dominant_threat: str


def _sorted_median(ordered: Sequence[float]) -> float:
    mid = len(ordered) // 2
    if len(ordered) % 2 == 1:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def estimate_noise_floor(powers_dbm: Sequence[float], quantile: float = 0.25) -> float:
    """Estimate RF noise floor in dBm using a robust lower quantile."""
    if not powers_dbm or not all(math.isfinite(p) for p in powers_dbm):
        raise ValueError("powers_dbm must be non-empty and finite")
    if not 0.0 < quantile <= 0.9:
        raise ValueError("quantile must be in (0, 0.9]")
    ordered = sorted(powers_dbm)
    pos = quantile * (len(ordered) - 1)
    whole = math.floor(pos)
    if whole < pos <= whole + 1e-9:
        pos = whole
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    frac = pos - lo
    return ordered[lo] * (1.0 - frac) + ordered[hi] * frac


def estimate_noise_mad_db(powers_dbm: Sequence[float]) -> float:
    """Estimate robust noise spread in dB using scaled median absolute deviation."""
    if not powers_dbm or not all(math.isfinite(p) for p in powers_dbm):
        raise ValueError("powers_dbm must be non-empty and finite")
    ordered = sorted(powers_dbm)
    med = _sorted_median(ordered)
    devs = sorted(abs(val - med) for val in ordered)
    return 1.4826 * _sorted_median(devs)


def classify_jammer_span(
    bandwidth_hz: float,
    total_span_hz: float,
    cfg: RadarConfig = RadarConfig(),
) -> str:
    """Classify an interference band as narrowband or wideband."""
    if (
        not math.isfinite(bandwidth_hz)
        or not math.isfinite(total_span_hz)
        or bandwidth_hz <= 0.0
        or total_span_hz <= 0.0
    ):
        raise ValueError("bandwidth_hz and total_span_hz must be finite and positive")
    duty = bandwidth_hz / total_span_hz
    if not math.isfinite(cfg.wideband_min_hz):
        raise ValueError("wideband_min_hz must be finite")
    if bandwidth_hz >= cfg.wideband_min_hz or duty >= cfg.wideband_duty_ratio:
        return "wideband"
    return "narrowband"


def _build_span(
    frame: SpectrumFrame,
    start_idx: int,
    end_idx: int,
    total_span_hz: float,
    cfg: RadarConfig,
) -> InterferenceSpan:
    bins = frame.powers_dbm[start_idx : end_idx + 1]
    count = end_idx - start_idx + 1
    mean_dbm = sum(bins) / count
    if min(bins) == max(bins):
        mean_dbm = min(bins)
    bw_hz = count * frame.bin_width_hz
    start_hz = frame.start_freq_hz + start_idx * frame.bin_width_hz
    return InterferenceSpan(
        kind=classify_jammer_span(bw_hz, total_span_hz, cfg),
        start_freq_hz=start_hz,
        end_freq_hz=start_hz + bw_hz,
        bandwidth_hz=bw_hz,
        peak_dbm=max(bins),
        mean_dbm=mean_dbm,
        bin_count=count,
    )



def detect_interference_spans(
    frame: SpectrumFrame,
    noise_floor_dbm: float,
    cfg: RadarConfig = RadarConfig(),
) -> list[InterferenceSpan]:
    """Extract contiguous interference bands above the noise floor margin."""
    if not math.isfinite(cfg.interference_margin_db):
        raise ValueError("interference_margin_db must be finite")
    if not math.isfinite(noise_floor_dbm):
        raise ValueError("noise_floor_dbm must be finite")
    threshold = noise_floor_dbm + cfg.interference_margin_db
    total_span_hz = len(frame.powers_dbm) * frame.bin_width_hz
    spans: list[InterferenceSpan] = []
    run_start: int | None = None
    for idx, power in enumerate(frame.powers_dbm):
        if power >= threshold:
            run_start = idx if run_start is None else run_start
        elif run_start is not None:
            spans.append(_build_span(frame, run_start, idx - 1, total_span_hz, cfg))
            run_start = None
    if run_start is not None:
        spans.append(_build_span(frame, run_start, len(frame.powers_dbm) - 1, total_span_hz, cfg))
    return spans


def channel_bins(band: ChannelBand, frame: SpectrumFrame) -> tuple[float, ...]:
    """Slice power bins overlapping the candidate channel frequency band."""
    ch_start = band.center_freq_hz - 0.5 * band.bandwidth_hz
    ch_end = band.center_freq_hz + 0.5 * band.bandwidth_hz
    bins: list[float] = []
    for idx, power in enumerate(frame.powers_dbm):
        bin_start = frame.start_freq_hz + idx * frame.bin_width_hz
        bin_end = bin_start + frame.bin_width_hz
        if bin_end > ch_start and bin_start < ch_end:
            bins.append(power)
    if not bins:
        raise ValueError(f"channel {band.channel_id} outside spectrum frame")
    return tuple(bins)


def score_channel(
    band: ChannelBand,
    frame: SpectrumFrame,
    noise_floor_dbm: float,
    persistence: float = 0.0,
    cfg: RadarConfig = RadarConfig(),
) -> ChannelScore:
    """Compute cleanliness score [0, 1] and jam state for a single channel."""
    if not math.isfinite(noise_floor_dbm):
        raise ValueError("noise_floor_dbm must be finite")
    bins = channel_bins(band, frame)
    threshold = noise_floor_dbm + cfg.interference_margin_db
    occupied = sum(1 for p in bins if p >= threshold)
    occupancy = occupied / len(bins)
    peak_dbm = max(bins)
    excess_db = max(0.0, peak_dbm - noise_floor_dbm)
    excess_penalty = min(1.0, excess_db / (3.0 * cfg.interference_margin_db))
    if not math.isfinite(persistence):
        raise ValueError("persistence must be finite")
    persist = max(0.0, min(1.0, persistence))
    penalty = min(1.0, 0.45 * occupancy + 0.35 * excess_penalty + cfg.persistence_penalty * persist)
    return ChannelScore(
        channel_id=band.channel_id,
        center_freq_hz=band.center_freq_hz,
        bandwidth_hz=band.bandwidth_hz,
        clean_score=max(0.0, min(1.0, 1.0 - penalty)),
        peak_dbm=peak_dbm,
        occupancy_ratio=occupancy,
        jammed=occupied > 0,
    )


def _dominant_threat(spans: Sequence[InterferenceSpan]) -> str:
    kinds = {span.kind for span in spans}
    if not kinds:
        return "none"
    if len(kinds) > 1:
        return "mixed"
    return next(iter(kinds))


class SpectrumRadar:
    """Rolling RF spectrum waterfall and channel quality monitor."""

    def __init__(
        self,
        channels: Sequence[ChannelBand],
        config: RadarConfig | None = None,
    ) -> None:
        if not channels:
            raise ValueError("channels must not be empty")
        self.channels = tuple(channels)
        self.config = config or RadarConfig()
        self._frames: deque[SpectrumFrame] = deque(maxlen=self.config.window_frames)
        self._history: dict[int, deque[bool]] = {
            ch.channel_id: deque(maxlen=self.config.window_frames) for ch in self.channels
        }
        self._last_snapshot: RadarSnapshot | None = None

    def waterfall_profile(self) -> tuple[float, ...]:
        """Return time-averaged dBm power per frequency bin across the window."""
        if not self._frames:
            return ()
        n_bins = len(self._frames[0].powers_dbm)
        n_frames = len(self._frames)
        profile: list[float] = []
        for i in range(n_bins):
            vals = [frame.powers_dbm[i] for frame in self._frames]
            mean = sum(vals) / n_frames
            if min(vals) == max(vals):
                mean = min(vals)
            profile.append(mean)
        return tuple(profile)

    def cleanest_channels(self, limit: int | None = None) -> list[ChannelScore]:
        """Return latest ranked channel scores from cleanest to most degraded."""
        if self._last_snapshot is None:
            return []
        if limit is not None and not math.isfinite(limit):
            raise ValueError("limit must be finite")
        scores = list(self._last_snapshot.channel_scores)
        return scores if limit is None else scores[: max(0, limit)]

    def _validate_grid(self, frame: SpectrumFrame) -> None:
        if not self._frames:
            return
        ref = self._frames[0]
        if (
            len(frame.powers_dbm) == len(ref.powers_dbm)
            and frame.bin_width_hz == ref.bin_width_hz
            and frame.start_freq_hz != ref.start_freq_hz
            and math.isclose(frame.start_freq_hz, ref.start_freq_hz)
        ):
            raise ValueError("start frequency must match the waterfall grid")
        if (
            len(frame.powers_dbm) == len(ref.powers_dbm)
            and frame.start_freq_hz == ref.start_freq_hz
            and frame.bin_width_hz != ref.bin_width_hz
            and math.isclose(frame.bin_width_hz, ref.bin_width_hz)
        ):
            raise ValueError("bin width must match the waterfall grid")
        if (
            len(frame.powers_dbm) != len(ref.powers_dbm)
            or not math.isclose(frame.start_freq_hz, ref.start_freq_hz)
            or not math.isclose(frame.bin_width_hz, ref.bin_width_hz)
        ):
            raise ValueError("frame frequency grid mismatches waterfall window")

    def ingest(self, frame: SpectrumFrame) -> RadarSnapshot:
        """Ingest a spectrum sweep frame and return updated radar classification."""
        self._validate_grid(frame)
        self._frames.append(frame)
        all_powers = [p for item in self._frames for p in item.powers_dbm]
        noise_floor = estimate_noise_floor(all_powers, self.config.noise_quantile)
        spans = tuple(detect_interference_spans(frame, noise_floor, self.config))
        scores: list[ChannelScore] = []
        for band in self.channels:
            instant = score_channel(band, frame, noise_floor, 0.0, self.config)
            hist = self._history[band.channel_id]
            hist.append(instant.jammed)
            persistence = sum(1 for flag in hist if flag) / len(hist)
            scores.append(score_channel(band, frame, noise_floor, persistence, self.config))
        scores.sort(key=lambda item: (-item.clean_score, item.peak_dbm, item.channel_id))
        snapshot = RadarSnapshot(
            timestamp_s=frame.timestamp_s,
            noise_floor_dbm=noise_floor,
            spans=spans,
            channel_scores=tuple(scores),
            dominant_threat=_dominant_threat(spans),
        )
        self._last_snapshot = snapshot
        return snapshot
