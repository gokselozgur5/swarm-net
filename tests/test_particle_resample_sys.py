import math
import pytest

from swarm_net.particle_resample_sys import systematic_resample


def test_rejects_invalid_inputs():
    with pytest.raises(ValueError):
        systematic_resample([])
    with pytest.raises(ValueError):
        systematic_resample([0.0, 0.0])
    with pytest.raises(ValueError):
        systematic_resample([1.0, -0.1])
    with pytest.raises(ValueError):
        systematic_resample([math.nan, 1.0])
    with pytest.raises(ValueError):
        systematic_resample([1.0, 1.0], offset=1.0)
    with pytest.raises(ValueError):
        systematic_resample([1.0, 1.0], offset=-0.1)


def test_uniform_weights_yield_identity_and_max_ess():
    res = systematic_resample([2.0, 2.0, 2.0, 2.0], offset=0.5)
    assert res.indices == [0, 1, 2, 3]
    assert math.isclose(res.ess, 4.0, rel_tol=1e-12)
    assert math.isclose(sum(res.normalized_weights), 1.0, rel_tol=1e-12)


def test_dominant_weight_concentrates_indices_and_lowers_ess():
    res = systematic_resample([0.0, 0.9, 0.1, 0.0], offset=0.75)
    assert res.indices == [1, 1, 1, 2]
    assert math.isclose(res.ess, 1.0 / 0.82, rel_tol=1e-12)
