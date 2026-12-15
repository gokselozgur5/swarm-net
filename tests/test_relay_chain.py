"""Unit tests for multi-hop airborne RF relay chain positioning."""

import signal

import pytest

from swarm_net.relay_chain import (
    ChainConfig,
    Point3D,
    distance_3d,
    hop_margin_db,
    plan_relay_chain,
    required_relays,
)


def test_required_relays_drops_extra_relay_past_integer() -> None:
    assert required_relays(0.1 + 0.1 + 0.1, 0.1) == 2
    assert required_relays(0.3, 0.1) == 2
    assert required_relays(0.1, 0.1) == 0
    assert required_relays(0.2, 0.1) == 1


def test_required_relays_boundaries() -> None:
    assert required_relays(500.0, 1000.0) == 0
    assert required_relays(1000.0, 1000.0) == 0
    assert required_relays(1001.0, 1000.0) == 1
    assert required_relays(3000.0, 1000.0) == 2
    with pytest.raises(ValueError):
        required_relays(100.0, 0.0)


def test_plan_relay_chain_direct_link() -> None:
    src = Point3D(0.0, 0.0, 100.0)
    dst = Point3D(100.0, 0.0, 100.0)
    plan = plan_relay_chain(src, dst, ChainConfig(max_hop_range_m=500.0))
    assert plan.relays == []
    assert plan.hop_distances_m == [100.0]
    assert plan.is_feasible is True


def test_plan_relay_chain_multi_hop_and_altitude_clamp() -> None:
    src = Point3D(0.0, 0.0, 10.0)
    dst = Point3D(300.0, 0.0, 10.0)
    cfg = ChainConfig(max_hop_range_m=120.0, min_altitude_m=60.0)
    plan = plan_relay_chain(src, dst, cfg)
    assert len(plan.relays) == 2
    assert all(r.z == 60.0 for r in plan.relays)
    assert plan.relays[0].x == pytest.approx(100.0)
    assert plan.relays[1].x == pytest.approx(200.0)
    assert distance_3d(src, plan.relays[0]) > 100.0
    assert plan.is_feasible is True


def test_plan_relay_chain_sizes_for_link_budget() -> None:
    plan_1km = plan_relay_chain(Point3D(0.0, 0.0, 100.0), Point3D(1000.0, 0.0, 100.0))
    assert len(plan_1km.relays) == 1
    assert plan_1km.is_feasible is True
    assert plan_1km.min_margin_db >= 0.0

    plan_3km = plan_relay_chain(Point3D(0.0, 0.0, 100.0), Point3D(3000.0, 0.0, 100.0))
    assert len(plan_3km.relays) == 3
    assert plan_3km.is_feasible is True
    assert plan_3km.min_margin_db >= 0.0


def test_plan_relay_chain_sizes_after_altitude_clamp() -> None:
    cfg = ChainConfig(max_hop_range_m=110.0, min_altitude_m=60.0)
    plan = plan_relay_chain(Point3D(0.0, 0.0, 10.0), Point3D(300.0, 0.0, 10.0), cfg)
    assert len(plan.relays) == 3
    assert plan.is_feasible is True
    assert all(d <= 110.0 for d in plan.hop_distances_m)


def test_relay_chain_non_finite_and_exponent_overflow() -> None:
    import pytest

    with pytest.raises(ValueError, match="finite"):
        required_relays(float("inf"), 100.0)
    with pytest.raises(ValueError, match="finite"):
        required_relays(100.0, float("nan"))
    with pytest.raises(ValueError, match="finite"):
        plan_relay_chain(Point3D(0.0, 0.0, 0.0), Point3D(float("inf"), 0.0, 0.0))

    cfg = ChainConfig(max_hop_range_m=500.0, path_loss_exp=1e-6)
    plan = plan_relay_chain(Point3D(0.0, 0.0, 100.0), Point3D(400.0, 0.0, 100.0), cfg)
    assert plan.is_feasible is True
    assert plan.relays == []


def test_plan_relay_chain_rejects_non_finite_config() -> None:
    def _alarm(_signum: int, _frame: object) -> None:
        raise TimeoutError("plan_relay_chain hung")

    previous = signal.signal(signal.SIGALRM, _alarm)
    try:
        signal.alarm(1)
        with pytest.raises(ValueError, match="finite"):
            plan_relay_chain(
                Point3D(0, 0, 0),
                Point3D(3000, 0, 0),
                ChainConfig(path_loss_exp=float("nan")),
            )
        signal.alarm(1)
        with pytest.raises(ValueError, match="finite"):
            plan_relay_chain(
                Point3D(0, 0, 0),
                Point3D(3000, 0, 0),
                ChainConfig(tx_power_dbm=float("nan")),
            )
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, previous)


def test_distance_3d_rejects_nan_component() -> None:
    assert distance_3d(Point3D(0, 0, 0), Point3D(3, 4, 0)) == 5.0
    with pytest.raises(ValueError):
        distance_3d(Point3D(float("nan"), 0, 0), Point3D(3, 4, 0))


def test_hop_margin_db_rejects_nan_distance() -> None:
    cfg = ChainConfig()
    assert hop_margin_db(100.0, cfg) == 21.0
    assert hop_margin_db(1.0, cfg) == 65.0
    with pytest.raises(ValueError):
        hop_margin_db(float("nan"), cfg)


def test_hop_margin_db_rejects_sub_meter_distance() -> None:
    cfg = ChainConfig()
    assert hop_margin_db(2.0, cfg) == pytest.approx(58.37734009539241)
    assert hop_margin_db(1.0, cfg) == 65.0
    for distance_m in (0.5, 0.0, -1.0):
        with pytest.raises(ValueError, match="distance_m must be at least 1"):
            hop_margin_db(distance_m, cfg)


def test_hop_margin_db_rejects_non_finite_path_loss_exp() -> None:
    assert hop_margin_db(100.0, ChainConfig()) == 21.0
    with pytest.raises(ValueError):
        hop_margin_db(100.0, ChainConfig(path_loss_exp=float("nan")))


def test_hop_margin_db_rejects_non_finite_tx_power_dbm() -> None:
    assert hop_margin_db(100.0, ChainConfig()) == 21.0
    with pytest.raises(ValueError):
        hop_margin_db(100.0, ChainConfig(tx_power_dbm=float("nan")))


def test_hop_margin_db_rejects_non_finite_rx_sensitivity_dbm() -> None:
    assert hop_margin_db(100.0, ChainConfig()) == 21.0
    with pytest.raises(ValueError):
        hop_margin_db(100.0, ChainConfig(rx_sensitivity_dbm=float("nan")))

