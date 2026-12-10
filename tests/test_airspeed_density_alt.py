import math

import pytest

from swarm_net.airspeed_density_alt import IsaAirInput, isa_air, rho0


def test_rejects_bad_inputs() -> None:
    with pytest.raises(ValueError):
        isa_air(
            IsaAirInput(
                pressure_pa=0.0,
                temperature_k=288.15,
                indicated_airspeed_mps=0.0,
            )
        )
    with pytest.raises(ValueError):
        isa_air(
            IsaAirInput(
                pressure_pa=101325.0,
                temperature_k=math.nan,
                indicated_airspeed_mps=0.0,
            )
        )
    with pytest.raises(ValueError):
        isa_air(
            IsaAirInput(
                pressure_pa=101325.0,
                temperature_k=288.15,
                indicated_airspeed_mps=-1.0,
            )
        )


def test_sea_level_isa_is_zero_altitude() -> None:
    out = isa_air(
        IsaAirInput(
            pressure_pa=101325.0,
            temperature_k=288.15,
            indicated_airspeed_mps=0.0,
        )
    )
    assert abs(out.density_kg_m3 - rho0()) < 1e-9
    assert abs(out.density_altitude_m - 0.0) < 1e-9
    assert abs(out.true_airspeed_mps - 0.0) < 1e-9


def test_measured_point() -> None:
    out = isa_air(
        IsaAirInput(
            pressure_pa=90000.0,
            temperature_k=280.0,
            indicated_airspeed_mps=50.0,
        )
    )
    assert abs(out.density_kg_m3 - 1.1197539025774987) < 1e-9
    assert abs(out.density_altitude_m - 751.2499053847639) < 1e-9
    assert abs(out.true_airspeed_mps - 52.296997966405534) < 1e-9
