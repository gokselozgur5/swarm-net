import math
import pytest

from swarm_net.payload_cg_trim import CgTrimConfig, compute_cg_trim


def test_compute_cg_shift_and_trim_moments():
    res = compute_cg_trim(8.0, (0.0, 0.0, 0.0), 2.0, (0.5, -0.25, 0.1))
    assert math.isclose(res.total_mass_kg, 10.0)
    assert math.isclose(res.cg_offset_xyz_m[0], 0.1)
    assert math.isclose(res.cg_offset_xyz_m[1], -0.05)
    assert math.isclose(res.pitch_trim_nm, 9.80665, rel_tol=1e-9)
    assert math.isclose(res.roll_trim_nm, -4.903325, rel_tol=1e-9)
    assert not res.saturated


def test_zero_payload_mass_gives_zero_shift():
    res = compute_cg_trim(5.0, (0.1, 0.2, 0.0), 0.0, (1.0, 1.0, 1.0))
    assert res.cg_offset_xyz_m == (0.0, 0.0, 0.0)
    assert res.pitch_trim_nm == 0.0
    assert res.roll_trim_nm == 0.0


def test_clamps_and_flags_saturation():
    cfg = CgTrimConfig(gravity_mps2=10.0, max_trim_moment_nm=5.0)
    res = compute_cg_trim(4.0, (0.0, 0.0, 0.0), 2.0, (1.0, 0.0, 0.0), cfg)
    assert res.saturated
    assert res.pitch_trim_nm == 5.0


@pytest.mark.parametrize("base_mass,payload_mass", [(0.0, 1.0), (5.0, -0.1), (math.nan, 1.0)])
def test_rejects_invalid_mass(base_mass, payload_mass):
    with pytest.raises(ValueError):
        compute_cg_trim(base_mass, (0.0, 0.0, 0.0), payload_mass, (0.0, 0.0, 0.0))


def test_rejects_non_finite_vector():
    with pytest.raises(ValueError):
        compute_cg_trim(5.0, (math.inf, 0.0, 0.0), 1.0, (0.0, 0.0, 0.0))
