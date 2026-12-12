import math
import pytest

from swarm_net.camera_ground_footprint import (
    CameraSpec,
    FootprintResult,
    SurveyParams,
    compute_footprint,
)


def _sample_cam() -> CameraSpec:
    return CameraSpec(
        focal_length_mm=24.0,
        sensor_width_mm=36.0,
        sensor_height_mm=24.0,
        image_width_px=6000,
        image_height_px=4000,
    )


def test_nadir_gsd_and_overlap_spacing() -> None:
    res = compute_footprint(
        _sample_cam(),
        SurveyParams(altitude_agl_m=100.0, tilt_deg=0.0, front_overlap=0.8, side_overlap=0.7),
    )
    assert res.footprint_width_m == pytest.approx(150.0, rel=1e-6)
    assert res.footprint_height_m == pytest.approx(100.0, rel=1e-6)
    assert res.gsd_cm_per_px == pytest.approx(2.5, rel=1e-6)
    assert res.trigger_interval_m == pytest.approx(20.0, rel=1e-6)
    assert res.line_spacing_m == pytest.approx(45.0, rel=1e-6)


def test_oblique_tilt_expands_footprint() -> None:
    r0 = compute_footprint(_sample_cam(), SurveyParams(altitude_agl_m=100.0, tilt_deg=0.0))
    r1 = compute_footprint(_sample_cam(), SurveyParams(altitude_agl_m=100.0, tilt_deg=30.0))
    assert r1.footprint_width_m > r0.footprint_width_m
    assert r1.footprint_height_m > r0.footprint_height_m
    assert r1.gsd_cm_per_px > r0.gsd_cm_per_px


@pytest.mark.parametrize("alt", [0.0, -10.0, math.nan, math.inf])
def test_rejects_invalid_altitude(alt: float) -> None:
    with pytest.raises(ValueError):
        compute_footprint(_sample_cam(), SurveyParams(altitude_agl_m=alt))


@pytest.mark.parametrize("tilt", [-1.0, 81.0, math.nan])
def test_rejects_invalid_tilt(tilt: float) -> None:
    with pytest.raises(ValueError):
        compute_footprint(_sample_cam(), SurveyParams(altitude_agl_m=50.0, tilt_deg=tilt))


@pytest.mark.parametrize("ov", [-0.1, 1.0, math.nan])
def test_rejects_invalid_overlap(ov: float) -> None:
    with pytest.raises(ValueError):
        compute_footprint(_sample_cam(), SurveyParams(altitude_agl_m=50.0, front_overlap=ov))


def test_finite_pixels_and_rejects_nan_height() -> None:
    res = compute_footprint(CameraSpec(10, 10, 10, 1000, 500), SurveyParams(100))
    assert res == FootprintResult(
        gsd_cm_per_px=20.0,
        footprint_width_m=100.0,
        footprint_height_m=100.0,
        trigger_interval_m=25.0,
        line_spacing_m=35.0,
    )
    with pytest.raises(ValueError):
        compute_footprint(CameraSpec(10, 10, 10, 1000, float("nan")), SurveyParams(100))
