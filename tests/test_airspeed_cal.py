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
