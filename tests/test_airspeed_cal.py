"""Unit tests for pitot-static airspeed calibration and IAS/CAS/TAS conversion."""

import math
import pytest

from swarm_net.airspeed_cal import (
    AirspeedCalibrator,
    ISA_SEA_LEVEL_DENSITY_KG_M3,
    ISA_SEA_LEVEL_PRESSURE_PA,
    PitotCalParams,
    air_density_from_pressure_temp,
    cas_to_dp,
    cas_to_ias,
    cas_to_tas,
    dp_to_cas,
    dp_to_ias,
    dp_to_tas,
    eas_to_tas,
    estimate_scale_and_offset,
    estimate_zero_offset,
    ias_to_cas,
    ias_to_dp,
    isa_pressure_temp,
    speed_of_sound,
    tas_to_cas,
    tas_to_dp,
    tas_to_eas,
)


def test_pitot_cal_params_validation_and_apply() -> None:
    params = PitotCalParams(scale_factor=1.08, zero_offset_pa=12.0, min_dp_pa=2.0)
    assert math.isclose(params.apply_dp(112.0), 108.0, rel_tol=1e-9)
    assert params.apply_dp(13.0) == 0.0 and params.apply_dp(5.0) == 0.0
    for kwargs in ({"scale_factor": 0.0}, {"position_scale": -1.0}, {"min_dp_pa": -0.1}):
        with pytest.raises(ValueError):
            PitotCalParams(**kwargs)


def test_atmospheric_density_sound_and_isa_profile() -> None:
    rho_sl = air_density_from_pressure_temp(ISA_SEA_LEVEL_PRESSURE_PA, 15.0)
    assert math.isclose(rho_sl, ISA_SEA_LEVEL_DENSITY_KG_M3, rel_tol=1e-4)
    assert math.isclose(speed_of_sound(15.0), 340.294, rel_tol=1e-4)
    p5k, t5k = isa_pressure_temp(5000.0)
    p15k, t15k = isa_pressure_temp(15000.0)
    assert 50000.0 < p5k < 60000.0 and math.isclose(t5k, -17.5, abs_tol=1e-6)
    assert p15k < p5k and math.isclose(t15k, -56.5, abs_tol=1e-6)


def test_sea_level_pressure_density_is_the_constant() -> None:
    assert air_density_from_pressure_temp(ISA_SEA_LEVEL_PRESSURE_PA, 15.0) == (
        ISA_SEA_LEVEL_DENSITY_KG_M3
    )
    assert air_density_from_pressure_temp(100000.0, 15.0) != ISA_SEA_LEVEL_DENSITY_KG_M3
    assert air_density_from_pressure_temp(ISA_SEA_LEVEL_PRESSURE_PA, 16.0) != (
        ISA_SEA_LEVEL_DENSITY_KG_M3
    )


def test_dp_ias_cas_roundtrips_and_position_error() -> None:
    assert dp_to_ias(-15.0) == 0.0 and dp_to_cas(0.0) == 0.0
    for speed in (12.0, 28.0, 65.0, 120.0):
        dp_inc = ias_to_dp(speed)
        assert math.isclose(dp_to_ias(dp_inc), speed, rel_tol=1e-9)
        dp_comp = cas_to_dp(speed)
        assert dp_comp >= dp_inc
        assert math.isclose(dp_to_cas(dp_comp), speed, rel_tol=1e-9)
    cas = ias_to_cas(25.0, position_scale=1.04, position_offset_mps=-0.5)
    assert math.isclose(cas, 25.5, rel_tol=1e-9)
    assert math.isclose(cas_to_ias(cas, position_scale=1.04, position_offset_mps=-0.5), 25.0, rel_tol=1e-9)
    assert ias_to_cas(0.0, position_scale=1.04, position_offset_mps=1.5) == 0.0


def test_cas_eas_tas_altitude_conversions() -> None:
    p_hi, t_hi = isa_pressure_temp(4000.0)
    rho_hi = air_density_from_pressure_temp(p_hi, t_hi)
    cas = 35.0
    tas = cas_to_tas(cas, static_pressure_pa=p_hi, temp_c=t_hi)
    assert tas > cas
    assert math.isclose(tas_to_cas(tas, static_pressure_pa=p_hi, temp_c=t_hi), cas, rel_tol=1e-9)
    assert math.isclose(dp_to_tas(tas_to_dp(tas, p_hi, t_hi), p_hi, t_hi), tas, rel_tol=1e-9)
    eas = tas_to_eas(tas, rho_hi)
    assert math.isclose(eas_to_tas(eas, rho_hi), tas, rel_tol=1e-9)
    assert math.isclose(eas, cas, rel_tol=2e-3)


def test_zero_offset_trimmed_mean_and_validation() -> None:
    samples = [9.8, 10.1, 10.0, 9.9, 10.2, 42.0, -25.0, 10.0, 10.1, 9.9]
    offset = estimate_zero_offset(samples, trim_fraction=0.2)
    assert math.isclose(offset, 10.0, abs_tol=1e-6)
    with pytest.raises(ValueError):
        estimate_zero_offset([])
    with pytest.raises(ValueError):
        estimate_zero_offset([1.0, 2.0], trim_fraction=0.5)


def test_estimate_zero_offset_reports_equal_sample_pressure() -> None:
    assert estimate_zero_offset([0.1] * 10) == 0.1
    assert estimate_zero_offset([3.7] * 10) == 3.7
    assert estimate_zero_offset([0.1], 0.0) == 0.1
    assert estimate_zero_offset([0.1, 0.2], 0.0) == 0.15000000000000002


def test_scale_and_offset_estimation_exact_and_fixed() -> None:
    true_scale, true_offset = 1.15, -14.0
    p, t = isa_pressure_temp(1500.0)
    tas_refs = [12.0, 18.0, 25.0, 32.0, 40.0]
    raw_dps = [tas_to_dp(v, p, t) / true_scale + true_offset for v in tas_refs]
    est = estimate_scale_and_offset(raw_dps, tas_refs, static_pressure_pa=p, temp_c=t)
    assert est.sample_count == len(tas_refs)
    assert math.isclose(est.params.scale_factor, true_scale, rel_tol=1e-9)
    assert math.isclose(est.params.zero_offset_pa, true_offset, abs_tol=1e-7)
    assert est.rmse_dp_pa < 1e-8 and est.rmse_tas_mps < 1e-8 and math.isclose(est.r_squared, 1.0)
    fixed = estimate_scale_and_offset(raw_dps, tas_refs, p, t, fixed_zero_offset_pa=true_offset)
    assert math.isclose(fixed.params.scale_factor, true_scale, rel_tol=1e-9)
    with pytest.raises(ValueError):
        estimate_scale_and_offset([5.0, 5.0], [10.0, 20.0])


def test_estimate_scale_and_offset_rejects_reference_variance_at_floor() -> None:
    raw = [0.0, 1.0]
    fixed = 0.0
    assert estimate_scale_and_offset(raw, [10.0, 10.0], fixed_zero_offset_pa=fixed).r_squared == 0.0
    d_below = 1.1539806177209705e-07
    with pytest.raises(ValueError, match="reference variance must exceed 1e-12"):
        estimate_scale_and_offset(raw, [10.0, 10.0 + d_below], fixed_zero_offset_pa=fixed)
    d_above = 1.1539806177296441e-07
    est_above = estimate_scale_and_offset(raw, [10.0, 10.0 + d_above], fixed_zero_offset_pa=fixed)
    assert est_above.r_squared < -1e15
    est_large = estimate_scale_and_offset(raw, [10.0, 10.0 + 1e-6], fixed_zero_offset_pa=fixed)
    assert est_large.r_squared == -49978927459352.8


def test_airspeed_calibrator_altitude_and_smoothing() -> None:
    params = PitotCalParams(scale_factor=1.05, zero_offset_pa=5.0, position_scale=1.02)
    cal = AirspeedCalibrator(params=params, ema_alpha=0.5)
    s1 = cal.convert_at_altitude(raw_dp_pa=405.0, altitude_m=2000.0)
    assert math.isclose(s1.calibrated_dp_pa, 420.0, rel_tol=1e-9)
    assert s1.tas_mps > s1.cas_mps > s1.ias_mps > 0.0 and 0.0 < s1.mach < 0.3
    s2 = cal.convert_at_altitude(raw_dp_pa=605.0, altitude_m=2000.0)
    assert math.isclose(s2.calibrated_dp_pa, 525.0, rel_tol=1e-9)
    cal.reset()
    cal.update_params(PitotCalParams())
    s3 = cal.convert(raw_dp_pa=500.0)
    assert math.isclose(s3.calibrated_dp_pa, 500.0, rel_tol=1e-9)
    assert cal.convert(raw_dp_pa=-10.0).tas_mps > 0.0
    cal.reset()
    assert cal.convert(raw_dp_pa=-10.0).tas_mps == 0.0
    with pytest.raises(ValueError):
        AirspeedCalibrator(ema_alpha=0.0)


def test_equal_pressure_stays_exact() -> None:
    cal = AirspeedCalibrator(ema_alpha=0.3)
    for _ in range(10):
        assert cal.convert(raw_dp_pa=0.1).calibrated_dp_pa == 0.1
    cal.reset()
    for _ in range(10):
        assert cal.convert(raw_dp_pa=0.5).calibrated_dp_pa == 0.5
    cal.reset()
    assert cal.convert(raw_dp_pa=0.1).calibrated_dp_pa == 0.1
    cal.reset()
    cal.convert(raw_dp_pa=0.1)
    assert cal.convert(raw_dp_pa=0.2).calibrated_dp_pa == 0.13
