"""Unit tests for swarm_net.param_hash_sync."""

import math
import pytest

from swarm_net.param_hash_sync import (
    FNV_OFFSET_BASIS,
    compute_param_table_hash,
    diff_param_tables,
    validate_params,
)


def test_order_independent_hash_and_empty_table() -> None:
    a = {"BATT_CAPACITY": 5200.0, "ATC_RAT_RLL_P": 0.15}
    b = {"ATC_RAT_RLL_P": 0.15, "BATT_CAPACITY": 5200.0}
    assert compute_param_table_hash(a) == compute_param_table_hash(b)
    assert compute_param_table_hash({}) == FNV_OFFSET_BASIS


def test_rejects_empty_name_and_non_finite() -> None:
    with pytest.raises(ValueError, match="empty"):
        validate_params({"  ": 1.0})
    with pytest.raises(ValueError, match="non-finite"):
        validate_params({"P1": math.nan})
    with pytest.raises(ValueError, match="non-finite"):
        validate_params({"P2": math.inf})


def test_diff_detects_added_removed_changed() -> None:
    local = {"A": 1.0, "B": 2.0, "C": 3.0}
    remote = {"B": 2.5, "C": 3.0, "D": 4.0}
    diff = diff_param_tables(local, remote)
    assert diff.added == ["D"]
    assert diff.removed == ["A"]
    assert diff.changed == ["B"]


def test_tiny_value_delta_is_a_change() -> None:
    diff = diff_param_tables({"gain": 1.0}, {"gain": 1.0 + 1e-13})
    assert diff.changed == ["gain"]
