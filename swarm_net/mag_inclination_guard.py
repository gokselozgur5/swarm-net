from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MagSample:
    bx: float
    by: float
    bz: float


@dataclass(frozen=True)
class MagGuardConfig:
    ref_norm_ut: float
    max_norm_rel_dev: float
    ref_dip_deg: float
    max_dip_dev_deg: float


@dataclass(frozen=True)
class MagGuardResult:
    norm_ut: float
    dip_deg: float
    norm_rel_dev: float
    dip_dev_deg: float
    is_emi_anomaly: bool


def evaluate_mag_sample(sample: MagSample, cfg: MagGuardConfig) -> MagGuardResult:
    cfg_vals = (cfg.ref_norm_ut, cfg.max_norm_rel_dev, cfg.ref_dip_deg, cfg.max_dip_dev_deg)
    if (
        any(not math.isfinite(v) for v in cfg_vals)
        or cfg.ref_norm_ut <= 0.0
        or cfg.max_norm_rel_dev < 0.0
        or cfg.max_dip_dev_deg < 0.0
        or abs(cfg.ref_dip_deg) > 90.0
    ):
        raise ValueError("invalid mag guard config")

    if not (math.isfinite(sample.bx) and math.isfinite(sample.by) and math.isfinite(sample.bz)):
        raise ValueError("invalid mag sample")

    horiz = math.hypot(sample.bx, sample.by)
    norm_ut = math.hypot(horiz, sample.bz)
    if norm_ut == 0.0:
        return MagGuardResult(0.0, 0.0, 1.0, abs(cfg.ref_dip_deg), True)

    dip_deg = math.degrees(math.atan2(sample.bz, horiz))
    norm_rel_dev = abs(norm_ut - cfg.ref_norm_ut) / cfg.ref_norm_ut
    dip_dev_deg = abs(dip_deg - cfg.ref_dip_deg)
    is_emi = norm_rel_dev > cfg.max_norm_rel_dev or dip_dev_deg > cfg.max_dip_dev_deg
    return MagGuardResult(norm_ut, dip_deg, norm_rel_dev, dip_dev_deg, is_emi)
