"""Unit tests for swarm_net.rf_link_handover."""

import math
import pytest

from swarm_net.rf_link_handover import HandoverConfig, RfLinkHandover


def test_config_rejects_invalid_values() -> None:
    with pytest.raises(ValueError):
        RfLinkHandover(HandoverConfig(hysteresis_db=-1.0))
    with pytest.raises(ValueError):
        RfLinkHandover(HandoverConfig(ttt_s=math.nan))
    with pytest.raises(ValueError):
        RfLinkHandover(HandoverConfig(min_rssi_dbm=-math.inf))


def test_update_rejects_invalid_dt() -> None:
    ctrl = RfLinkHandover()
    with pytest.raises(ValueError):
        ctrl.update([-70.0], -0.1)
    with pytest.raises(ValueError):
        ctrl.update([-70.0], math.nan)
    with pytest.raises(ValueError):
        ctrl.update([-70.0], math.inf)


def test_hysteresis_and_ttt_prevent_ping_pong() -> None:
    ctrl = RfLinkHandover(HandoverConfig(hysteresis_db=3.0, ttt_s=1.0, min_rssi_dbm=-95.0))
    d0 = ctrl.update([math.nan, -70.0, -72.0], 0.5)
    assert d0.active_relay == 1
    assert d0.switched is True

    d1 = ctrl.update([-68.0, -70.0, -72.0], 0.6)
    assert d1.active_relay == 1
    assert d1.switched is False

    d2 = ctrl.update([-65.0, -70.0, -72.0], 0.6)
    assert d2.active_relay == 1
    assert d2.pending_relay == 0
    assert d2.switched is False

    d3 = ctrl.update([-65.0, -70.0, -72.0], 0.5)
    assert d3.active_relay == 0
    assert d3.switched is True


def test_equal_rssi_keeps_first_relay() -> None:
    ctrl = RfLinkHandover()
    d = ctrl.update([-70.0, -70.0], 0.1)
    assert d.active_relay == 0
    assert d.switched is True


def test_all_relays_lost_resets_state() -> None:
    ctrl = RfLinkHandover()
    ctrl.update([-70.0, -80.0], 0.1)
    d = ctrl.update([-100.0, math.nan], 0.1)
    assert d.active_relay is None
    assert d.switched is False
