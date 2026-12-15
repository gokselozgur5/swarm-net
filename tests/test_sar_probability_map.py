"""Unit tests for Bayesian SAR probability map updater."""

import math
import pytest

from swarm_net.sar_probability_map import SarProbabilityMap, SensorModel


def test_validation_guards() -> None:
    with pytest.raises(ValueError):
        SarProbabilityMap(0, 3)
    with pytest.raises(ValueError):
        SarProbabilityMap(3, 0)

    grid = SarProbabilityMap(2, 2)
    with pytest.raises(ValueError):
        grid.update(0, 0, True, SensorModel(math.nan, 0.1))
    with pytest.raises(ValueError):
        grid.update(0, 0, True, SensorModel(1.2, 0.1))
    with pytest.raises(ValueError):
        grid.update(2, 0, True, SensorModel(0.9, 0.1))


def test_bayesian_update_and_highest_cell() -> None:
    grid = SarProbabilityMap(2, 2)
    sensor = SensorModel(p_detect=0.9, p_false_alarm=0.1)

    grid.update(1, 0, True, sensor)
    r, c, p = grid.highest_prob_cell()
    assert (r, c) == (1, 0)
    assert p > 0.7
    assert math.isclose(sum(grid.probs), 1.0, rel_tol=1e-9)

    grid.update(1, 0, False, sensor)
    _, _, p_after = grid.highest_prob_cell()
    assert math.isclose(p_after, 0.25, rel_tol=1e-9)


def test_uniform_grid_keeps_lowest_index() -> None:
    grid = SarProbabilityMap(2, 2)
    r, c, p = grid.highest_prob_cell()
    assert (r, c) == (0, 0)
    assert math.isclose(p, 0.25, rel_tol=1e-9)


def test_fresh_grid_probability_sums_to_one() -> None:
    assert sum(SarProbabilityMap(1, 10).probs) == 1.0
    assert sum(SarProbabilityMap(3, 3).probs) == 1.0
    assert SarProbabilityMap(2, 2).probs == [0.25, 0.25, 0.25, 0.25]
    assert SarProbabilityMap(1, 1).probs == [1.0]
