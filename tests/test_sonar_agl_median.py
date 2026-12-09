import math
import pytest

from swarm_net.sonar_agl_median import SonarAglConfig, SonarAglFilter


def test_rejects_invalid_config_and_non_finite_inputs() -> None:
    with pytest.raises(ValueError):
        SonarAglFilter(SonarAglConfig(window_size=0))
    f = SonarAglFilter(SonarAglConfig(window_size=3))
    with pytest.raises(ValueError):
        f.update(float("nan"), 0.0, 0.0)


def test_rejects_spike_and_applies_tilt_cosine_projection() -> None:
    f = SonarAglFilter(SonarAglConfig(window_size=3))
    f.update(4.0, 0.0, 0.0)
    f.update(25.0, 0.0, 0.0)
    out = f.update(4.0, 0.3, 0.2)
    assert math.isclose(out.median_slant_m, 4.0)
    assert math.isclose(out.agl_m, 4.0 * math.cos(0.3) * math.cos(0.2))
    assert out.valid


def test_flags_out_of_range_and_excess_tilt() -> None:
    f = SonarAglFilter(SonarAglConfig(window_size=2, min_range_m=0.2, max_range_m=12.0, max_tilt_rad=0.5))
    assert not f.update(0.1, 0.0, 0.0).valid
    assert not f.update(2.0, 0.8, 0.0).valid
    f.reset()
    assert f.update(2.0, 0.1, 0.1).valid
