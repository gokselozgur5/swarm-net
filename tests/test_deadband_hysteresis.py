import math
import pytest

from swarm_net.deadband_hysteresis import DeadbandHysteresis


def test_rejects_invalid_config_and_non_finite_inputs():
    for bad in (-0.1, 1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            DeadbandHysteresis(bad, 1.0)
    for bad_max in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            DeadbandHysteresis(0.1, bad_max)
    db = DeadbandHysteresis(0.1, 2.0)
    for bad_x in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            db.apply(bad_x)


def test_applies_symmetric_deadband_clamp_and_rescaling():
    db = DeadbandHysteresis(0.2, 10.0)
    assert db.apply(0.0) == 0.0
    assert db.apply(0.2) == 0.0
    assert db.apply(-0.2) == 0.0
    assert db.apply(0.6) == pytest.approx(5.0)
    assert db.apply(-0.6) == pytest.approx(-5.0)
    assert db.apply(1.5) == pytest.approx(10.0)
    assert db.apply(-1.5) == pytest.approx(-10.0)


def test_applies_batch_and_propagates_error():
    db = DeadbandHysteresis(0.2, 1.0)
    out = db.apply_batch([-1.0, 0.0, 0.2, 0.6])
    assert out == pytest.approx([-1.0, 0.0, 0.0, 0.5])
    with pytest.raises(ValueError):
        db.apply_batch([0.5, math.nan])
