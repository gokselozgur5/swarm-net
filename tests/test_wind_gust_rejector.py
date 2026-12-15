"""Unit tests for feedforward wind gust rejection and tilt compensation."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.wind_gust_rejector import (
    SensorMeasurement,
    WindGustRejector,
    WindRejectorConfig,
    accel_enu_to_body_tilt,
    compute_specific_force_residual,
    estimate_wind_from_velocity,
)


def test_validation_and_static_estimators() -> None:
    with pytest.raises(ValueError):
        WindRejectorConfig(mass_kg=0.0)
    with pytest.raises(ValueError):
        WindRejectorConfig(max_tilt_rad=math.pi / 2.0)
    with pytest.raises(ValueError):
        WindRejectorConfig(feedforward_gain=-0.1)
    with pytest.raises(ValueError):
        SensorMeasurement(Vec3(math.nan, 0.0, 0.0), Vec3(0.0, 0.0, 9.81))

    wind = estimate_wind_from_velocity(Vec3(12.0, -3.0, 0.5), Vec3(8.0, 1.0, 0.5))
    assert (wind.x, wind.y, wind.z) == pytest.approx((4.0, -4.0, 0.0), abs=1e-9)

    residual = compute_specific_force_residual(
        imu_specific_force_enu=Vec3(2.5, -1.0, 10.30665),
        commanded_accel_enu=Vec3(0.5, 0.0, 0.5),
        gravity_mps2=9.80665,
    )
    assert (residual.x, residual.y, residual.z) == pytest.approx((2.0, -1.0, 0.0), abs=1e-9)


def test_attitude_tilt_compensation_and_clamping() -> None:
    roll_e, pitch_e, scale_e, clamped_e = accel_enu_to_body_tilt(
        Vec3(2.0, 0.0, 0.0), yaw_rad=0.0, gravity_mps2=9.80665, max_tilt_rad=math.radians(30.0)
    )
    assert roll_e == pytest.approx(0.0, abs=1e-9)
    assert pitch_e == pytest.approx(-math.atan2(2.0, 9.80665), abs=1e-9)
    assert scale_e == pytest.approx(1.0 / math.cos(pitch_e), abs=1e-9)
    assert clamped_e is False

    roll_n, pitch_n, _, _ = accel_enu_to_body_tilt(
        Vec3(2.0, 0.0, 0.0), yaw_rad=math.pi / 2.0, gravity_mps2=9.80665, max_tilt_rad=math.radians(30.0)
    )
    assert pitch_n == pytest.approx(0.0, abs=1e-9)
    assert roll_n == pytest.approx(math.atan2(2.0, 9.80665), abs=1e-9)

    roll_c, pitch_c, scale_c, clamped_c = accel_enu_to_body_tilt(
        Vec3(15.0, 15.0, 0.0), yaw_rad=0.0, gravity_mps2=9.80665, max_tilt_rad=0.4
    )
    assert clamped_c is True
    assert math.hypot(roll_c, pitch_c) == pytest.approx(0.4, abs=1e-9)
    assert scale_c > 1.0


def test_gust_rejector_convergence_and_fallback() -> None:
    cfg = WindRejectorConfig(mass_kg=1.5, drag_coeff=0.45, observer_gain=8.0, air_lpf_tau_s=0.05)
    rej = WindGustRejector(cfg)
    with pytest.raises(ValueError):
        rej.update(SensorMeasurement(Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, cfg.gravity_mps2)), dt=0.0)

    hover = SensorMeasurement(Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, cfg.gravity_mps2))
    out_hover = rej.update(hover, dt=0.02)
    assert out_hover.estimate.gust_active is False
    assert out_hover.thrust_scale == pytest.approx(1.0, abs=1e-6)

    gust_sample = SensorMeasurement(
        ground_vel_enu=Vec3(0.0, 0.0, 0.0),
        airspeed_vec_enu=Vec3(-6.0, 2.0, 0.0),
        imu_specific_force_enu=Vec3(2.4, -0.8, cfg.gravity_mps2),
        yaw_rad=0.0,
    )
    for _ in range(40):
        out = rej.update(gust_sample, dt=0.05)
    assert out.estimate.gust_active is True
    assert out.estimate.wind_vel_enu.x == pytest.approx(6.0, abs=0.05)
    assert out.estimate.wind_vel_enu.y == pytest.approx(-2.0, abs=0.05)
    assert out.feedforward_accel_enu.x == pytest.approx(-2.4, abs=0.05)
    assert out.pitch_comp_rad > 0.0

    rej.reset()
    no_pitot = SensorMeasurement(Vec3(0.0, 0.0, 0.0), Vec3(1.5, 0.0, cfg.gravity_mps2))
    for _ in range(40):
        fb = rej.update(no_pitot, dt=0.05)
    assert fb.estimate.wind_vel_enu.x == pytest.approx(5.0, abs=0.05)
    assert fb.feedforward_accel_enu.x == pytest.approx(-1.5, abs=0.05)


def test_vertical_accel_below_point_one_g_is_rejected() -> None:
    allowed = accel_enu_to_body_tilt(Vec3(0.2, 0.0, -7.84532), yaw_rad=0.0)
    assert allowed[1] == pytest.approx(-0.10162036931266168)
    assert allowed[2] == pytest.approx(0.20103713204779858)

    floor = accel_enu_to_body_tilt(Vec3(0.2, 0.0, -8.825985), yaw_rad=0.0)
    assert floor[1] == pytest.approx(-0.20118424810456934)
    assert floor[2] == pytest.approx(0.10205845610239273)

    with pytest.raises(
        ValueError,
        match="vertical acceleration must keep effective up at least 0.1 g",
    ):
        accel_enu_to_body_tilt(Vec3(0.2, 0.0, -9.80665), yaw_rad=0.0)


def test_accel_enu_to_body_tilt_rejects_cosine_inside_thrust_floor() -> None:
    g = 9.80665
    accel = Vec3(1e6, 0.0, 0.0)
    thirty = accel_enu_to_body_tilt(accel, 0.0, g, max_tilt_rad=math.radians(30.0))
    assert thirty[2] == 1.1547005383792515 and thirty[3] is True
    near = accel_enu_to_body_tilt(accel, 0.0, g, max_tilt_rad=1.5697963266282298)
    assert near[2] == 999.9999999998881 and near[3] is True
    with pytest.raises(ValueError, match="tilt cosine must reach 1e-3"):
        accel_enu_to_body_tilt(accel, 0.0, g, max_tilt_rad=1.56979632662823)

