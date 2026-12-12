from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CameraSpec:
    focal_length_mm: float
    sensor_width_mm: float
    sensor_height_mm: float
    image_width_px: int
    image_height_px: int


@dataclass(frozen=True)
class SurveyParams:
    altitude_agl_m: float
    tilt_deg: float = 0.0
    front_overlap: float = 0.75
    side_overlap: float = 0.65


@dataclass(frozen=True)
class FootprintResult:
    gsd_cm_per_px: float
    footprint_width_m: float
    footprint_height_m: float
    trigger_interval_m: float
    line_spacing_m: float


def validate_camera_spec(spec: CameraSpec) -> None:
    dims = (spec.focal_length_mm, spec.sensor_width_mm, spec.sensor_height_mm)
    if any(not math.isfinite(v) or v <= 0.0 for v in dims):
        raise ValueError("camera focal length and sensor dimensions must be finite and positive")
    pixels = (spec.image_width_px, spec.image_height_px)
    if any(not math.isfinite(px) or px <= 0 for px in pixels):
        raise ValueError("image pixel dimensions must be positive")


def validate_survey_params(params: SurveyParams) -> None:
    if not math.isfinite(params.altitude_agl_m) or params.altitude_agl_m <= 0.0:
        raise ValueError("altitude_agl_m must be finite and positive")
    if not math.isfinite(params.tilt_deg) or not (0.0 <= params.tilt_deg <= 80.0):
        raise ValueError("tilt_deg must be finite in [0, 80]")
    for ov in (params.front_overlap, params.side_overlap):
        if not math.isfinite(ov) or not (0.0 <= ov < 1.0):
            raise ValueError("overlap fractions must be finite in [0.0, 1.0)")


def compute_footprint(spec: CameraSpec, params: SurveyParams) -> FootprintResult:
    validate_camera_spec(spec)
    validate_survey_params(params)
    cos_tilt = math.cos(math.radians(params.tilt_deg))
    slant_m = params.altitude_agl_m / cos_tilt
    width_m = slant_m * (spec.sensor_width_mm / spec.focal_length_mm)
    height_m = slant_m * (spec.sensor_height_mm / spec.focal_length_mm) / cos_tilt
    gsd_w = (width_m * 100.0) / spec.image_width_px
    gsd_h = (height_m * 100.0) / spec.image_height_px
    return FootprintResult(
        gsd_cm_per_px=max(gsd_w, gsd_h),
        footprint_width_m=width_m,
        footprint_height_m=height_m,
        trigger_interval_m=height_m * (1.0 - params.front_overlap),
        line_spacing_m=width_m * (1.0 - params.side_overlap),
    )
