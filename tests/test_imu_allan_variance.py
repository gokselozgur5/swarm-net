"""Unit tests for overlapping Allan variance analyzer."""

import math
import pytest

from swarm_net.imu_allan_variance import compute_overlapping_allan_variance


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        compute_overlapping_allan_variance([0.0, 0.0, 0.0], 0.0)
    with pytest.raises(ValueError):
        compute_overlapping_allan_variance([0.0, 0.0], 100.0)
    with pytest.raises(ValueError):
        compute_overlapping_allan_variance([0.0, math.nan, 0.0], 100.0)
    with pytest.raises(ValueError):
        compute_overlapping_allan_variance([0.0, math.inf, 0.0], 100.0)


def test_constant_signal_has_zero_allan_variance() -> None:
    res = compute_overlapping_allan_variance([1.5] * 32, 100.0)
    assert res.cluster_sizes == [1, 2, 4, 8]
    assert all(v == 0.0 for v in res.allan_variances)
    assert all(d == 0.0 for d in res.allan_deviations)


def test_alternating_signal_matches_exact_avar() -> None:
    res = compute_overlapping_allan_variance([1.0, -1.0, 1.0, -1.0, 1.0], 10.0, [1])
    assert res.taus_s == pytest.approx([0.1])
    assert res.allan_variances[0] == pytest.approx(2.0)
    assert res.allan_deviations[0] == pytest.approx(math.sqrt(2.0))
