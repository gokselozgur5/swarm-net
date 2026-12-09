"""Unit tests for UWB NLOS range-bias classifier."""

import math
import pytest
from swarm_net.uwb_nlos_classifier import NlosClass, NlosConfig, classify_uwb_nlos


def test_los_uncertain_nlos_and_clamping() -> None:
    cfg = NlosConfig()
    los = classify_uwb_nlos(10.0, -80.0, -84.0, cfg)
    assert los.nlos_class is NlosClass.LOS
    assert los.nlos_prob == 0.0
    assert math.isclose(los.corrected_range_m, 10.0)
    assert math.isclose(los.variance_m2, cfg.base_var_m2)

    mid = classify_uwb_nlos(10.0, -75.0, -84.0, cfg)
    assert mid.nlos_class is NlosClass.UNCERTAIN
    assert math.isclose(mid.nlos_prob, 0.5)
    assert math.isclose(mid.corrected_range_m, 9.25)

    nlos = classify_uwb_nlos(1.0, -70.0, -85.0, cfg)
    assert nlos.nlos_class is NlosClass.NLOS
    assert nlos.nlos_prob == 1.0
    assert nlos.corrected_range_m == 0.0
    assert math.isclose(nlos.variance_m2, cfg.base_var_m2 * cfg.nlos_var_scale)


def test_invalid_inputs_and_config() -> None:
    with pytest.raises(ValueError):
        classify_uwb_nlos(math.nan, -80.0, -84.0)
    with pytest.raises(ValueError):
        classify_uwb_nlos(-1.0, -80.0, -84.0)
    with pytest.raises(ValueError):
        classify_uwb_nlos(5.0, -80.0, -84.0, NlosConfig(los_delta_db=12.0, nlos_delta_db=6.0))
