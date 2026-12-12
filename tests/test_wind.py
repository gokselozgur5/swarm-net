"""Tests for 3D gust wind field and drift compensation."""

import math

import pytest

from swarm_net.models import Vec3
from swarm_net.wind import DriftCompensator, WindConfig, WindField


def test_steady_wind_without_gusts() -> None:
    cfg = WindConfig(base_wind=Vec3(3.0, -2.0, 0.5))
    field = WindField(cfg)
    sampled = field.sample(Vec3(10.0, 20.0, 5.0), time_s=4.0)
    assert sampled == Vec3(3.0, -2.0, 0.5)


def test_gust_field_varies_with_time_and_space() -> None:
    cfg = WindConfig(
        base_wind=Vec3(1.0, 0.0, 0.0),
        gust_amplitude=Vec3(2.0, 3.0, 1.0),
        gust_frequency_hz=0.5,
        spatial_scale_m=10.0,
    )
    field = WindField(cfg)
    w0 = field.sample(Vec3(0.0, 0.0, 0.0), time_s=0.0)
    w1 = field.sample(Vec3(0.0, 0.0, 0.0), time_s=0.5)
    assert math.isclose(w0.x, 1.0, abs_tol=1e-6)
    assert math.isclose(w0.y, 3.0, abs_tol=1e-6)
    assert math.isclose(w1.x, 3.0, abs_tol=1e-6)
    assert math.isclose(w1.y, 0.0, abs_tol=1e-6)


def test_drift_compensator_cancels_steady_wind() -> None:
    cfg = WindConfig(base_wind=Vec3(4.0, -1.0, 0.5), max_compensation_speed=20.0)
    comp = DriftCompensator(WindField(cfg), gain=1.0)
    cmd = comp.compensate_velocity(Vec3(5.0, 2.0, 0.0), Vec3(0.0, 0.0, 0.0), 1.0)
    assert math.isclose(cmd.x, 1.0, abs_tol=1e-6)
    assert math.isclose(cmd.y, 3.0, abs_tol=1e-6)
    assert math.isclose(cmd.z, -0.5, abs_tol=1e-6)


def test_drift_compensator_clamps_to_max_speed() -> None:
    cfg = WindConfig(base_wind=Vec3(-20.0, 0.0, 0.0), max_compensation_speed=10.0)
    comp = DriftCompensator(WindField(cfg), gain=1.0)
    cmd = comp.compensate_velocity(Vec3(5.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0)
    speed = math.sqrt(cmd.x ** 2 + cmd.y ** 2 + cmd.z ** 2)
    assert math.isclose(speed, 10.0, abs_tol=1e-6)


def test_wind_rejects_non_finite_inputs_and_clamps_zero_limit() -> None:
    field = WindField(WindConfig(base_wind=Vec3(2.0, 0.0, 0.0), max_compensation_speed=0.0))
    with pytest.raises(ValueError, match="finite"):
        field.sample(Vec3(0.0, 0.0, 0.0), time_s=math.nan)
    comp = DriftCompensator(field, gain=1.0)
    with pytest.raises(ValueError, match="finite"):
        comp.compensate_velocity(Vec3(math.inf, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0)
    assert comp.compensate_velocity(Vec3(5.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0) == Vec3(0.0, 0.0, 0.0)


def test_drift_compensator_rejects_non_finite_gain() -> None:
    field = WindField(WindConfig(base_wind=Vec3(4.0, 0.0, 0.0)))
    finite = DriftCompensator(field, 0.5).compensate_velocity(
        Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert finite.x == 8.0
    with pytest.raises(ValueError, match="finite"):
        DriftCompensator(field, float("nan")).compensate_velocity(
            Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
        )


def test_drift_compensator_rejects_negative_gain() -> None:
    field = WindField(WindConfig(base_wind=Vec3(4.0, 0.0, 0.0)))
    half = DriftCompensator(field, 0.5).compensate_velocity(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert half.x == -2.0
    zero = DriftCompensator(field, 0.0).compensate_velocity(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert zero.x == 0.0
    with pytest.raises(ValueError, match="gain must be non-negative"):
        DriftCompensator(field, -1.0).compensate_velocity(
            Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
        )


def test_drift_compensator_rejects_gain_above_one() -> None:
    field = WindField(WindConfig(base_wind=Vec3(4.0, 0.0, 0.0)))
    half = DriftCompensator(field, 0.5).compensate_velocity(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert half.x == -2.0
    full = DriftCompensator(field, 1.0).compensate_velocity(
        Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert full.x == -4.0
    with pytest.raises(ValueError, match="gain must not exceed 1"):
        DriftCompensator(field, 1.5).compensate_velocity(
            Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
        )


def test_drift_compensator_rejects_non_finite_speed_cap() -> None:
    finite_field = WindField(
        WindConfig(base_wind=Vec3(4.0, 0.0, 0.0), max_compensation_speed=15.0)
    )
    finite = DriftCompensator(finite_field, 0.5).compensate_velocity(
        Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
    )
    assert finite.x == 8.0
    nan_field = WindField(
        WindConfig(base_wind=Vec3(4.0, 0.0, 0.0), max_compensation_speed=float("nan"))
    )
    with pytest.raises(ValueError, match="finite"):
        DriftCompensator(nan_field, 0.5).compensate_velocity(
            Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0
        )


def test_sample_rejects_non_finite_gust_frequency() -> None:
    amp = Vec3(2.0, 0.0, 0.0)
    pos = Vec3(0.0, 0.0, 0.0)
    finite = WindField(WindConfig(gust_amplitude=amp)).sample(pos, 1.0)
    assert finite.x == 2.0
    with pytest.raises(ValueError, match="finite"):
        WindField(
            WindConfig(gust_amplitude=amp, gust_frequency_hz=float("nan"))
        ).sample(pos, 1.0)


def test_sample_rejects_spatial_scale_below_phase_floor() -> None:
    amp = Vec3(1.0, 0.0, 0.0)
    pos = Vec3(1.0, 0.0, 0.0)
    twenty = WindField(
        WindConfig(
            gust_amplitude=amp, gust_frequency_hz=0.0, spatial_scale_m=20.0
        )
    )
    assert twenty.sample(pos, 0.0).x == pytest.approx(0.04997916927067833)
    floor = WindField(
        WindConfig(
            gust_amplitude=amp, gust_frequency_hz=0.0, spatial_scale_m=1e-6
        )
    )
    assert floor.sample(pos, 0.0).x == pytest.approx(-0.34999350217129294)
    for scale in (1e-12, 0.0, -1.0):
        with pytest.raises(
            ValueError, match="spatial_scale_m must be at least 1e-6"
        ):
            WindField(
                WindConfig(
                    gust_amplitude=amp,
                    gust_frequency_hz=0.0,
                    spatial_scale_m=scale,
                )
            ).sample(pos, 0.0)


def test_sample_rejects_non_finite_spatial_scale() -> None:
    amp = Vec3(2.0, 0.0, 0.0)
    pos = Vec3(20.0, 0.0, 0.0)
    finite = WindField(
        WindConfig(gust_amplitude=amp, spatial_scale_m=20.0)
    ).sample(pos, 0.0)
    assert finite.x == 1.682941969615793
    with pytest.raises(ValueError, match="finite"):
        WindField(
            WindConfig(gust_amplitude=amp, spatial_scale_m=float("nan"))
        ).sample(pos, 0.0)


def test_sample_rejects_non_finite_gust_amplitude() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    finite = WindField(
        WindConfig(gust_amplitude=Vec3(2.0, 0.0, 0.0))
    ).sample(pos, 1.0)
    assert finite.x == 2.0
    with pytest.raises(ValueError, match="finite"):
        WindField(
            WindConfig(gust_amplitude=Vec3(float("nan"), 0.0, 0.0))
        ).sample(pos, 1.0)


def test_sample_rejects_non_finite_base_wind() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    finite = WindField(WindConfig(base_wind=Vec3(3.0, 0.0, 0.0))).sample(pos, 0.0)
    assert finite.x == 3.0
    with pytest.raises(ValueError, match="finite"):
        WindField(
            WindConfig(base_wind=Vec3(float("nan"), 0.0, 0.0))
        ).sample(pos, 0.0)
