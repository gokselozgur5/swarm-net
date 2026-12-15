"""IR/visible optical strobe ID decoder and bearing triangulation localizer."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .models import Vec3

VALID_BANDS = ("ir", "visible")


@dataclass(frozen=True)
class StrobePulse:
    """Single optical intensity sample captured on an IR or visible sensor."""

    timestamp_s: float
    intensity: float
    band: str = "ir"


@dataclass(frozen=True)
class StrobeFrame:
    """Decoded optical strobe identifier frame with parity verification."""

    beacon_id: int
    band: str
    frame_start_s: float
    bit_period_s: float
    bit_count: int
    contrast_ratio: float
    parity_valid: bool


@dataclass(frozen=True)
class BearingObservation:
    """Line-of-sight azimuth/elevation ray from an observer drone."""

    observer_id: str
    observer_pos: Vec3
    azimuth_rad: float
    elevation_rad: float = 0.0
    confidence: float = 1.0
    beacon_id: Optional[int] = None
    timestamp_s: Optional[float] = None


@dataclass(frozen=True)
class StrobeConfig:
    """Configuration for optical strobe framing, threshold, and parity."""

    bit_period_s: float = 0.02
    preamble_bits: tuple[int, ...] = (1, 1, 1, 0)
    id_bits: int = 8
    parity_bit: bool = True
    threshold: Optional[float] = None
    min_contrast: float = 1.5


@dataclass(frozen=True)
class TriangulationConfig:
    """Configuration for 2D/3D optical bearing triangulation and gating."""

    max_range_m: float = 10000.0
    min_baseline_m: float = 0.5
    min_cross_sin: float = 0.05
    regularization: float = 1e-10
    residual_scale_rad: float = 0.05


@dataclass(frozen=True)
class OpticalLocalization:
    """Triangulated 2D/3D optical beacon position and quality metrics."""

    beacon_id: Optional[int]
    position: Vec3
    is_3d: bool
    angular_rms_rad: float
    baseline_m: float
    gdop_proxy: float
    confidence: float
    used_observations: int


def validate_strobe_config(cfg: StrobeConfig) -> None:
    """Validate optical strobe timing, framing, and threshold bounds."""
    if not math.isfinite(cfg.bit_period_s) or cfg.bit_period_s <= 0.0:
        raise ValueError("bit_period_s must be finite and positive")
    if not cfg.preamble_bits or any(b not in (0, 1) for b in cfg.preamble_bits):
        raise ValueError("preamble_bits must be a non-empty sequence of 0 and 1")
    if isinstance(cfg.id_bits, bool) or cfg.id_bits < 1 or cfg.id_bits > 32:
        raise ValueError("id_bits must be an integer in [1, 32]")
    if cfg.threshold is not None and not math.isfinite(cfg.threshold):
        raise ValueError("threshold must be finite when specified")
    if not math.isfinite(cfg.min_contrast) or cfg.min_contrast < 1.0:
        raise ValueError("min_contrast must be finite and >= 1.0")


def validate_triangulation_config(cfg: TriangulationConfig) -> None:
    """Validate range, baseline, crossing-angle, and residual scale bounds."""
    pos = (cfg.max_range_m, cfg.min_baseline_m, cfg.residual_scale_rad)
    if not all(math.isfinite(v) and v > 0.0 for v in pos):
        raise ValueError("max_range_m, min_baseline_m, and residual_scale_rad must be finite and positive")
    if not math.isfinite(cfg.min_cross_sin) or not (0.0 < cfg.min_cross_sin < 1.0):
        raise ValueError("min_cross_sin must be finite in (0, 1)")
    if not math.isfinite(cfg.regularization) or cfg.regularization < 0.0:
        raise ValueError("regularization must be finite and non-negative")


def encode_strobe_bits(beacon_id: int, config: StrobeConfig = StrobeConfig()) -> list[int]:
    """Encode preamble, beacon ID bits, and optional even parity bit."""
    validate_strobe_config(config)
    max_id = (1 << config.id_bits) - 1
    if isinstance(beacon_id, bool) or not isinstance(beacon_id, int) or not (0 <= beacon_id <= max_id):
        raise ValueError(f"beacon_id must be an integer in [0, {max_id}]")
    payload = [(beacon_id >> shift) & 1 for shift in range(config.id_bits - 1, -1, -1)]
    body = payload + ([sum(payload) & 1] if config.parity_bit else [])
    stuffed: list[int] = []
    ones = 0
    for i, bit in enumerate(body):
        stuffed.append(bit)
        ones = ones + 1 if bit == 1 else 0
        if ones == 2 and i + 1 < len(body):
            stuffed.append(0)
            ones = 0
    return list(config.preamble_bits) + stuffed


def encode_strobe_samples(
    beacon_id: int,
    sample_rate_hz: float,
    config: StrobeConfig = StrobeConfig(),
    band: str = "ir",
    high_intensity: float = 1.0,
    low_intensity: float = 0.05,
    start_s: float = 0.0,
) -> list[StrobePulse]:
    """Synthesize optical StrobePulse samples for a beacon ID frame."""
    if band not in VALID_BANDS:
        raise ValueError(f"band must be one of {VALID_BANDS}")
    if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0.0:
        raise ValueError("sample_rate_hz must be finite and positive")
    if not (math.isfinite(low_intensity) and math.isfinite(high_intensity) and math.isfinite(start_s)):
        raise ValueError("intensities and start_s must be finite")
    if low_intensity < 0.0 or high_intensity <= low_intensity:
        raise ValueError("high_intensity must exceed non-negative low_intensity")
    bits = encode_strobe_bits(beacon_id, config)
    spb = max(1, round(sample_rate_hz * config.bit_period_s))
    dt = config.bit_period_s / spb
    return [
        StrobePulse(
            timestamp_s=start_s + (slot * spb + k + 0.5) * dt,
            intensity=high_intensity if bit else low_intensity,
            band=band,
        )
        for slot, bit in enumerate(bits)
        for k in range(spb)
    ]


def _validate_samples(samples: Sequence[StrobePulse]) -> str:
    """Validate optical pulse stream finiteness, monotonicity, and band."""
    if not samples:
        raise ValueError("samples must not be empty")
    band = samples[0].band
    if band not in VALID_BANDS:
        raise ValueError(f"band must be one of {VALID_BANDS}")
    prev_t = -math.inf
    for sample in samples:
        if sample.band != band:
            raise ValueError("all samples in a stream must share the same band")
        if not math.isfinite(sample.timestamp_s) or not math.isfinite(sample.intensity):
            raise ValueError("sample timestamp_s and intensity must be finite")
        if sample.intensity < 0.0:
            raise ValueError("sample intensity must be non-negative")
        if sample.timestamp_s < prev_t:
            raise ValueError("sample timestamps must be non-decreasing")
        prev_t = sample.timestamp_s
    return band


def _binarize_samples(
    samples: Sequence[StrobePulse],
    config: StrobeConfig,
) -> tuple[float, float, list[Optional[int]]]:
    """Bin pulse intensities by bit_period_s and threshold into bit slots."""
    intensities = [s.intensity for s in samples]
    low, high = min(intensities), max(intensities)
    if 0.0 < low < 1e-9:
        raise ValueError("positive sample low intensity must be at least 1e-9")
    if low == 0.0 and high / 1e-9 < config.min_contrast:
        raise ValueError("zero dark level needs a bright pulse above the contrast floor")
    contrast = high / max(low, 1e-9)
    if contrast < config.min_contrast:
        return samples[0].timestamp_s, contrast, []
    thresh = config.threshold if config.threshold is not None else 0.5 * (low + high)
    bp = config.bit_period_s
    t_first = samples[0].timestamp_s
    edges = [
        0.5 * (samples[i - 1].timestamp_s + samples[i].timestamp_s)
        for i in range(1, len(samples))
        if (samples[i - 1].intensity >= thresh) != (samples[i].intensity >= thresh)
    ]
    if edges:
        sin_s = sum(math.sin(2.0 * math.pi * ((e - t_first) % bp) / bp) for e in edges)
        cos_s = sum(math.cos(2.0 * math.pi * ((e - t_first) % bp) / bp) for e in edges)
        phase = (math.atan2(sin_s, cos_s) / (2.0 * math.pi) * bp) % bp
        if 0.0 < phase <= 1e-9:
            raise ValueError("phase must exceed 1e-9")
        t0 = t_first + phase - (bp if phase > 1e-9 else 0.0)
    else:
        t0 = t_first
    buckets: dict[int, list[float]] = {}
    for s in samples:
        ratio = (s.timestamp_s - t0) / bp
        if math.floor(ratio + 1e-9) != math.floor(ratio):
            raise ValueError("sample slot must match the bit period")
        slot = int(math.floor((s.timestamp_s - t0) / bp + 1e-9))
        buckets.setdefault(slot, []).append(s.intensity)
    max_slot = max(buckets)
    bits: list[Optional[int]] = []
    for idx in range(max_slot + 1):
        vals = buckets.get(idx)
        bits.append(None if not vals else (1 if (sum(vals) / len(vals)) >= thresh else 0))
    return t0, contrast, bits


def _decode_frame_at(
    bits: Sequence[Optional[int]],
    idx: int,
    config: StrobeConfig,
    band: str,
    t0: float,
    contrast: float,
) -> Optional[StrobeFrame]:
    plen = len(config.preamble_bits)
    need = config.id_bits + (1 if config.parity_bit else 0)
    if idx + plen + need > len(bits) or tuple(bits[idx : idx + plen]) != config.preamble_bits:
        return None
    raw: list[int] = []
    pos, ones = idx + plen, 0
    while len(raw) < need:
        if pos >= len(bits):
            return None
        sample = bits[pos]
        if sample is None:
            return None
        bit = int(sample)
        pos += 1
        raw.append(bit)
        ones = ones + 1 if bit == 1 else 0
        if ones == 2 and len(raw) < need:
            if pos >= len(bits) or bits[pos] != 0:
                return None
            pos += 1
            ones = 0
    payload = raw[: config.id_bits]
    beacon_id = 0
    for bit in payload:
        beacon_id = (beacon_id << 1) | bit
    parity_valid = (raw[config.id_bits] == (sum(payload) & 1)) if config.parity_bit else True
    return StrobeFrame(
        beacon_id=beacon_id,
        band=band,
        frame_start_s=t0 + idx * config.bit_period_s,
        bit_period_s=config.bit_period_s,
        bit_count=pos - idx,
        contrast_ratio=contrast,
        parity_valid=parity_valid,
    )


def decode_strobe_stream(
    samples: Sequence[StrobePulse],
    config: StrobeConfig = StrobeConfig(),
    require_valid_parity: bool = False,
) -> list[StrobeFrame]:
    """Decode optical strobe frames from a StrobePulse stream."""
    validate_strobe_config(config)
    band = _validate_samples(samples)
    t0, contrast, bits = _binarize_samples(samples, config)
    min_len = len(config.preamble_bits) + config.id_bits + (1 if config.parity_bit else 0)
    frames: list[StrobeFrame] = []
    idx = 0
    while idx + min_len <= len(bits):
        frame = _decode_frame_at(bits, idx, config, band, t0, contrast)
        if frame is not None and (not require_valid_parity or frame.parity_valid):
            frames.append(frame)
            idx += frame.bit_count
        else:
            idx += 1
    return frames


def bearing_to_unit_vector(azimuth_rad: float, elevation_rad: float = 0.0) -> Vec3:
    """Convert azimuth and elevation radians into a 3D unit ray vector."""
    if not (math.isfinite(azimuth_rad) and math.isfinite(elevation_rad)):
        raise ValueError("azimuth_rad and elevation_rad must be finite")
    half_pi = 0.5 * math.pi
    if half_pi < abs(elevation_rad) <= half_pi + 1e-9:
        raise ValueError("elevation_rad must not pass pi/2")
    if abs(elevation_rad) > 0.5 * math.pi + 1e-9:
        raise ValueError("elevation_rad must lie within [-pi/2, pi/2]")
    cos_el = math.cos(elevation_rad)
    return Vec3(
        cos_el * math.cos(azimuth_rad),
        cos_el * math.sin(azimuth_rad),
        math.sin(elevation_rad),
    )


def validate_bearing_observation(obs: BearingObservation) -> None:
    """Validate finiteness, elevation bounds, and positive confidence."""
    p = obs.observer_pos
    vals = (p.x, p.y, p.z, obs.azimuth_rad, obs.elevation_rad, obs.confidence)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"bearing observation from {obs.observer_id!r} has non-finite values")
    if obs.confidence <= 0.0:
        raise ValueError(f"bearing observation from {obs.observer_id!r} confidence must be > 0")
    half_pi = 0.5 * math.pi
    if half_pi < abs(obs.elevation_rad) <= half_pi + 1e-9:
        raise ValueError(
            f"bearing observation from {obs.observer_id!r} elevation must not pass pi/2"
        )
    if abs(obs.elevation_rad) > 0.5 * math.pi + 1e-9:
        raise ValueError(f"bearing observation from {obs.observer_id!r} elevation out of range")
    if obs.timestamp_s is not None and not math.isfinite(obs.timestamp_s):
        raise ValueError(f"bearing observation from {obs.observer_id!r} timestamp_s must be finite")


def _geometry_spread(observations: Sequence[BearingObservation], rays: Sequence[Vec3]) -> tuple[float, float]:
    max_baseline = 0.0
    max_cross = 0.0
    for i in range(len(observations)):
        pi, di = observations[i].observer_pos, rays[i]
        for j in range(i + 1, len(observations)):
            max_baseline = max(max_baseline, pi.distance_to(observations[j].observer_pos))
            dj = rays[j]
            cx = di.y * dj.z - di.z * dj.y
            cy = di.z * dj.x - di.x * dj.z
            cz = di.x * dj.y - di.y * dj.x
            max_cross = max(max_cross, math.sqrt(cx * cx + cy * cy + cz * cz))
    return max_baseline, max_cross


def _solve_linear_system(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    n = len(rhs)
    aug = [row[:] + [rhs[idx]] for idx, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) <= 1e-12:
            raise ValueError("singular triangulation geometry")
        aug[col], aug[pivot] = aug[pivot], aug[col]
        inv_diag = 1.0 / aug[col][col]
        for j in range(col, n + 1):
            aug[col][j] *= inv_diag
        for row in range(n):
            if row != col and aug[row][col] != 0.0:
                factor = aug[row][col]
                for j in range(col, n + 1):
                    aug[row][j] -= factor * aug[col][j]
    return [aug[i][n] for i in range(n)]


def _solve_ray_intersection(
    observations: Sequence[BearingObservation],
    rays: Sequence[Vec3],
    is_3d: bool,
    regularization: float,
) -> Vec3:
    dim = 3 if is_3d else 2
    equal_conf = all(o.confidence == observations[0].confidence for o in observations)
    total_w = sum(o.confidence for o in observations)
    if equal_conf:
        center = [
            sum(getattr(o.observer_pos, ax) for o in observations) / len(observations)
            for ax in ("x", "y", "z")[:dim]
        ]
    else:
        center = [
            sum(o.confidence * getattr(o.observer_pos, ax) for o in observations) / total_w
            for ax in ("x", "y", "z")[:dim]
        ]
    a_mat = [[regularization if i == j else 0.0 for j in range(dim)] for i in range(dim)]
    b_vec = [0.0] * dim
    for obs, ray in zip(observations, rays):
        d = (ray.x, ray.y, ray.z) if is_3d else (math.cos(obs.azimuth_rad), math.sin(obs.azimuth_rad))
        p = (obs.observer_pos.x - center[0], obs.observer_pos.y - center[1], obs.observer_pos.z - (center[2] if is_3d else 0.0))
        w = 1.0 if equal_conf else obs.confidence
        for r in range(dim):
            for c in range(dim):
                proj = (1.0 if r == c else 0.0) - d[r] * d[c]
                a_mat[r][c] += w * proj
                b_vec[r] += w * proj * p[c]
    sol = _solve_linear_system(a_mat, b_vec)
    if is_3d:
        return Vec3(center[0] + sol[0], center[1] + sol[1], center[2] + sol[2])
    mean_z = sum(o.confidence * o.observer_pos.z for o in observations) / total_w
    if all(o.confidence == observations[0].confidence for o in observations):
        mean_z = sum(o.observer_pos.z for o in observations) / len(observations)
    return Vec3(center[0] + sol[0], center[1] + sol[1], mean_z)


def _detect_bearing_is_3d(observations: Sequence[BearingObservation], force_2d: Optional[bool]) -> bool:
    if force_2d is not None:
        return not force_2d
    has_elev = any(abs(o.elevation_rad) > 1e-6 for o in observations)
    zs = [o.observer_pos.z for o in observations]
    return has_elev or (max(zs) - min(zs)) > 1e-6


def _evaluate_bearing_fit(
    est: Vec3,
    observations: Sequence[BearingObservation],
    rays: Sequence[Vec3],
    is_3d: bool,
    max_range_m: float,
) -> float:
    weighted_sq = 0.0
    total_w = 0.0
    for obs, ray in zip(observations, rays):
        dx = est.x - obs.observer_pos.x
        dy = est.y - obs.observer_pos.y
        dz = (est.z - obs.observer_pos.z) if is_3d else 0.0
        dir_vec = (ray.x, ray.y, ray.z) if is_3d else (math.cos(obs.azimuth_rad), math.sin(obs.azimuth_rad), 0.0)
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        forward = dx * dir_vec[0] + dy * dir_vec[1] + dz * dir_vec[2]
        if dist <= 1e-9 or forward <= 0.0:
            raise ValueError("rays diverge behind an observer (cheirality check failed)")
        if dist > max_range_m:
            raise ValueError("triangulated range exceeds max_range_m")
        ang = math.acos(max(-1.0, min(1.0, forward / dist)))
        weighted_sq += obs.confidence * ang * ang
        total_w += obs.confidence
    return math.sqrt(weighted_sq / total_w)


def triangulate_bearings(
    observations: Sequence[BearingObservation],
    config: TriangulationConfig = TriangulationConfig(),
    force_2d: Optional[bool] = None,
    beacon_id: Optional[int] = None,
) -> OpticalLocalization:
    """Triangulate 2D/3D beacon position from multi-observer optical bearings."""
    validate_triangulation_config(config)
    selected = [o for o in observations if beacon_id is None or o.beacon_id == beacon_id]
    if len(selected) < 2:
        raise ValueError("at least 2 bearing observations are required for triangulation")
    for obs in selected:
        validate_bearing_observation(obs)
    is_3d = _detect_bearing_is_3d(selected, force_2d)
    rays = [bearing_to_unit_vector(o.azimuth_rad, o.elevation_rad if is_3d else 0.0) for o in selected]
    baseline, max_cross = _geometry_spread(selected, rays)
    if baseline < config.min_baseline_m:
        raise ValueError("observer baseline is below min_baseline_m")
    if max_cross < config.min_cross_sin:
        raise ValueError("bearing rays are nearly parallel (insufficient crossing angle)")
    if max_cross < 1e-6:
        raise ValueError("bearing cross sine must be at least 1e-6")
    est = _solve_ray_intersection(selected, rays, is_3d, config.regularization)
    rms = _evaluate_bearing_fit(est, selected, rays, is_3d, config.max_range_m)
    gdop_proxy = 1.0 / max(max_cross, 1e-6)
    confidence = min(1.0, max_cross) * math.exp(-rms / config.residual_scale_rad)
    ids = {o.beacon_id for o in selected if o.beacon_id is not None}
    resolved_id = beacon_id if beacon_id is not None else (next(iter(ids)) if len(ids) == 1 else None)
    return OpticalLocalization(
        beacon_id=resolved_id,
        position=est,
        is_3d=is_3d,
        angular_rms_rad=rms,
        baseline_m=baseline,
        gdop_proxy=gdop_proxy,
        confidence=confidence,
        used_observations=len(selected),
    )


class OpticalBeaconTracker:
    """Stateful optical strobe decoder and multi-beacon bearing localizer."""

    def __init__(
        self,
        strobe_config: StrobeConfig = StrobeConfig(),
        triangulation_config: TriangulationConfig = TriangulationConfig(),
        max_bearings_per_observer: int = 16,
        bearing_ttl_s: Optional[float] = None,
    ) -> None:
        validate_strobe_config(strobe_config)
        validate_triangulation_config(triangulation_config)
        if isinstance(max_bearings_per_observer, bool) or max_bearings_per_observer < 1:
            raise ValueError("max_bearings_per_observer must be a positive integer")
        if bearing_ttl_s is not None and (not math.isfinite(bearing_ttl_s) or bearing_ttl_s <= 0.0):
            raise ValueError("bearing_ttl_s must be finite and positive when specified")
        self.strobe_config = strobe_config
        self.triangulation_config = triangulation_config
        self.max_bearings_per_observer = max_bearings_per_observer
        self.bearing_ttl_s = bearing_ttl_s
        self._observations: dict[int, dict[str, deque[BearingObservation]]] = {}

    def add_bearing(self, obs: BearingObservation) -> None:
        """Record a validated bearing observation in a bounded per-observer window."""
        validate_bearing_observation(obs)
        if obs.beacon_id is None:
            raise ValueError("tracker observations must carry a beacon_id")
        if self.bearing_ttl_s is not None and obs.timestamp_s is not None:
            self.prune(obs.timestamp_s - self.bearing_ttl_s, beacon_id=obs.beacon_id)
        per_obs = self._observations.setdefault(obs.beacon_id, {})
        per_obs.setdefault(obs.observer_id, deque(maxlen=self.max_bearings_per_observer)).append(obs)

    def clear(self, beacon_id: Optional[int] = None) -> None:
        """Remove stored bearings for one beacon or all tracked beacons."""
        self._observations.clear() if beacon_id is None else self._observations.pop(beacon_id, None)

    def prune(self, min_timestamp_s: float, beacon_id: Optional[int] = None) -> int:
        """Drop timestamped bearings older than min_timestamp_s and return removed count."""
        if not math.isfinite(min_timestamp_s):
            raise ValueError("min_timestamp_s must be finite")
        removed = 0
        for bid in ([beacon_id] if beacon_id is not None else list(self._observations)):
            per_obs = self._observations.get(bid, {})
            for obs_id in list(per_obs):
                win = per_obs[obs_id]
                kept = deque((o for o in win if o.timestamp_s is None or o.timestamp_s >= min_timestamp_s), maxlen=self.max_bearings_per_observer)
                removed += len(win) - len(kept)
                if kept:
                    per_obs[obs_id] = kept
                else:
                    del per_obs[obs_id]
            if bid in self._observations and not per_obs:
                del self._observations[bid]
        return removed

    def _beacon_observations(self, beacon_id: int) -> list[BearingObservation]:
        return [o for win in self._observations.get(beacon_id, {}).values() for o in win]

    def localize_beacon(self, beacon_id: int, force_2d: Optional[bool] = None) -> OpticalLocalization:
        """Triangulate a single tracked beacon ID from accumulated bearings."""
        obs = self._beacon_observations(beacon_id)
        return triangulate_bearings(obs, self.triangulation_config, force_2d=force_2d, beacon_id=beacon_id)

    def ingest_strobe(
        self,
        observer_id: str,
        observer_pos: Vec3,
        azimuth_rad: float,
        samples: Sequence[StrobePulse],
        elevation_rad: float = 0.0,
        confidence: float = 1.0,
    ) -> list[StrobeFrame]:
        """Decode valid strobe frames and associate bearing rays with each ID."""
        frames = decode_strobe_stream(samples, self.strobe_config, require_valid_parity=True)
        latest_ts: dict[int, float] = {f.beacon_id: f.frame_start_s for f in frames}
        for beacon_id, ts in latest_ts.items():
            self.add_bearing(
                BearingObservation(
                    observer_id=observer_id,
                    observer_pos=observer_pos,
                    azimuth_rad=azimuth_rad,
                    elevation_rad=elevation_rad,
                    confidence=confidence,
                    beacon_id=beacon_id,
                    timestamp_s=ts,
                )
            )
        return frames

    def localize_all(self, force_2d: Optional[bool] = None) -> dict[int, OpticalLocalization]:
        """Triangulate all tracked beacons that have at least 2 bearing rays."""
        results: dict[int, OpticalLocalization] = {}
        for bid in sorted(self._observations.keys()):
            obs = self._beacon_observations(bid)
            if len(obs) < 2:
                continue
            try:
                results[bid] = triangulate_bearings(
                    obs, self.triangulation_config, force_2d=force_2d, beacon_id=bid
                )
            except ValueError:
                continue
        return results
