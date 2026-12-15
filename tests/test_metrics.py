"""Unit tests for swarm_net.metrics KPIs."""

import math
import pytest

from swarm_net.metrics import (
    compute_collision_margin,
    compute_energy_kpis,
    compute_formation_error,
    compute_link_uptime,
    compute_swarm_kpis,
)
from swarm_net.models import DroneState, Vec3


def test_formation_error_empty_returns_zero() -> None:
    assert compute_formation_error({}, {}) == 0.0


def test_formation_error_matched_drones() -> None:
    positions = {
        "d1": Vec3(3.0, 4.0, 0.0),
        "d2": Vec3(0.0, 0.0, 0.0),
    }
    targets = {
        "d1": Vec3(0.0, 0.0, 0.0),
        "d2": Vec3(0.0, 0.0, 0.0),
        "d3": Vec3(10.0, 0.0, 0.0),
    }
    assert compute_formation_error(positions, targets) == pytest.approx(2.5)


def test_compute_formation_error_reports_equal_offset() -> None:
    ten_positions = {f"d{i}": Vec3(0.0, 0.0, 0.0) for i in range(10)}
    ten_targets_01 = {f"d{i}": Vec3(0.1, 0.0, 0.0) for i in range(10)}
    assert compute_formation_error(ten_positions, ten_targets_01) == 0.1

    ten_targets_37 = {f"d{i}": Vec3(3.7, 0.0, 0.0) for i in range(10)}
    assert compute_formation_error(ten_positions, ten_targets_37) == 3.7

    one = {"d0": Vec3(0.0, 0.0, 0.0)}
    assert compute_formation_error(one, {"d0": Vec3(0.1, 0.0, 0.0)}) == 0.1

    two_positions = {"d1": Vec3(0.0, 0.0, 0.0), "d2": Vec3(0.0, 0.0, 0.0)}
    two_targets = {"d1": Vec3(0.1, 0.0, 0.0), "d2": Vec3(0.2, 0.0, 0.0)}
    assert compute_formation_error(two_positions, two_targets) == 0.15000000000000002


def test_link_uptime_empty_and_mixed() -> None:
    assert compute_link_uptime([]) == 0.0
    assert compute_link_uptime([True, False, True, True]) == pytest.approx(0.75)


def test_energy_kpis_ignores_dead_drones() -> None:
    drones = [
        DroneState("d1", Vec3(0.0, 0.0, 0.0), battery=80.0, alive=True),
        DroneState("d2", Vec3(5.0, 0.0, 0.0), battery=40.0, alive=True),
        DroneState("d3", Vec3(10.0, 0.0, 0.0), battery=5.0, alive=False),
    ]
    mean_bat, min_bat = compute_energy_kpis(drones)
    assert mean_bat == pytest.approx(60.0)
    assert min_bat == pytest.approx(40.0)
    assert compute_energy_kpis([]) == (0.0, 0.0)


def test_collision_margin_and_aggregator() -> None:
    drones = [
        DroneState("d1", Vec3(0.0, 0.0, 0.0), battery=90.0, alive=True),
        DroneState("d2", Vec3(3.0, 0.0, 0.0), battery=70.0, alive=True),
    ]
    min_sep, margin = compute_collision_margin(drones, safe_radius_m=2.0)
    assert min_sep == pytest.approx(3.0)
    assert margin == pytest.approx(1.0)
    assert math.isinf(compute_collision_margin(drones[:1])[0])

    report = compute_swarm_kpis(
        drones,
        targets={"d1": Vec3(0.0, 0.0, 0.0), "d2": Vec3(3.0, 0.0, 0.0)},
        link_samples=[True, True],
        safe_radius_m=2.0,
    )
    assert report.formation_error_m == pytest.approx(0.0)
    assert report.link_uptime_ratio == pytest.approx(1.0)
    assert report.mean_battery_pct == pytest.approx(80.0)
    assert report.min_battery_pct == pytest.approx(70.0)
    assert report.collision_margin_m == pytest.approx(1.0)


@pytest.mark.parametrize("value", [2**1024, -(2**1024), [10**400], (-10**400,), [True], float("inf")])
def test_unrepresentable_diagnostic_charge_preserves_source(value):
    row = DroneState("sample", Vec3(0, 0, 0), battery=value)
    assert row.charge() is None
    assert row.battery is value


@pytest.mark.parametrize("value,expected", [([2**1023], float(2**1023)), (0, 0.0), (50.5, 50.5)])
def test_representable_diagnostic_charge_returns_float(value, expected):
    row = DroneState("sample", Vec3(0, 0, 0), battery=value)
    result = row.charge()
    assert isinstance(result, float)
    assert result == expected


def test_energy_kpis_reads_nested_status_without_changing_observations():
    flag = ([False],)
    rows = [
        DroneState("active", Vec3(0, 0, 0), battery=80.0),
        DroneState("inactive", Vec3(0, 0, 0), battery=40.0, alive=flag),
    ]
    assert compute_energy_kpis(rows) == (80.0, 80.0)
    assert rows[1].alive is flag


def test_energy_kpis_uses_finite_readings_without_normalizing_in_place():
    reading = [(frozenset({50.0}),)]
    flag = [(True,)]
    rows = [
        DroneState("first", Vec3(0, 0, 0), battery=reading, alive=flag),
        DroneState("second", Vec3(0, 0, 0), battery=90.0),
    ]
    for bad in (None, float("nan"), [True], [], [10, 20], 10**400):
        rows.append(DroneState("missing", Vec3(0, 0, 0), battery=bad))
    assert compute_energy_kpis(rows) == (70.0, 50.0)
    assert compute_energy_kpis(rows) == (70.0, 50.0)
    assert compute_energy_kpis(rows[2:]) == (0.0, 0.0)
    assert rows[0].battery is reading and rows[0].alive is flag


def test_compute_energy_kpis_reports_equal_battery() -> None:
    ten_at_01 = [
        DroneState(f"d{i}", Vec3(0.0, 0.0, 0.0), battery=0.1, alive=True) for i in range(10)
    ]
    assert compute_energy_kpis(ten_at_01) == (0.1, 0.1)

    ten_at_37 = [
        DroneState(f"d{i}", Vec3(0.0, 0.0, 0.0), battery=3.7, alive=True) for i in range(10)
    ]
    assert compute_energy_kpis(ten_at_37) == (3.7, 3.7)

    one_at_01 = [DroneState("d0", Vec3(0.0, 0.0, 0.0), battery=0.1, alive=True)]
    assert compute_energy_kpis(one_at_01) == (0.1, 0.1)

    mixed = [
        DroneState("a", Vec3(0.0, 0.0, 0.0), battery=0.1, alive=True),
        DroneState("b", Vec3(0.0, 0.0, 0.0), battery=0.2, alive=True),
    ]
    assert compute_energy_kpis(mixed) == (0.15000000000000002, 0.1)


def test_battery_reading_factory_builds_a_scalar_observation():
    reading = [(50.0,)]
    row = DroneState.from_battery_reading("sample", Vec3(0, 0, 0), reading)
    assert row.battery == 50.0
    assert reading == [(50.0,)]


@pytest.mark.parametrize("bad", [[], [10, 20], [True], ["unknown"], float("inf"), 10**400])
def test_battery_reading_factory_rejects_unavailable_values(bad):
    with pytest.raises(ValueError, match="battery"):
        DroneState.from_battery_reading("sample", Vec3(0, 0, 0), bad)


@pytest.mark.parametrize("invalid", [math.nan, math.inf, -math.inf])
def test_unknown_position_cannot_hide_a_measured_separation_violation(invalid):
    lost = DroneState("lost", Vec3(invalid, 0, 10))
    first = DroneState("first", Vec3(0, 0, 10))
    second = DroneState("second", Vec3(1, 0, 10))
    targets = {"lost": first.position, "second": first.position}
    for rows in ([lost, first, second], [first, lost, second], [first, second, lost]):
        assert compute_collision_margin(rows) == (1.0, -1.0)
        report = compute_swarm_kpis(rows, targets, [])
        assert (report.min_separation_m, report.collision_margin_m) == (1.0, -1.0)
        assert report.formation_error_m == 1.0
        assert report.excluded_position_count == 1
    assert compute_formation_error({"lost": lost.position}, targets) == 0.0


def _pair_one_metre_apart() -> list[DroneState]:
    return [
        DroneState("d1", Vec3(0.0, 0.0, 0.0)),
        DroneState("d2", Vec3(1.0, 0.0, 0.0)),
    ]


@pytest.mark.parametrize("radius", [math.nan, math.inf, -math.inf, -1.0])
def test_collision_margin_rejects_non_finite_or_negative_radius(radius: float) -> None:
    drones = _pair_one_metre_apart()
    with pytest.raises(ValueError, match="safe_radius_m"):
        compute_collision_margin(drones, safe_radius_m=radius)
    with pytest.raises(ValueError, match="safe_radius_m"):
        compute_swarm_kpis(drones, {}, [], safe_radius_m=radius)


def test_collision_margin_keeps_finite_overlap_and_zero_radius() -> None:
    drones = _pair_one_metre_apart()
    assert compute_collision_margin(drones, safe_radius_m=2.0) == (1.0, -1.0)
    assert compute_collision_margin(drones, safe_radius_m=0.0) == (1.0, 1.0)
    report = compute_swarm_kpis(drones, {}, [], safe_radius_m=0.0)
    assert report.collision_margin_m == 1.0
