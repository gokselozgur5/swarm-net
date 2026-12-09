import math
import pytest
from swarm_net.rssi_logdist_trilat import (
    RssiAnchor2D,
    RssiLogDistConfig,
    rssi_to_range_m,
    trilaterate_2d_rssi,
)


def _cfg() -> RssiLogDistConfig:
    return RssiLogDistConfig(tx_power_1m_dbm=-40.0, path_loss_exp=2.0)


def test_rssi_to_range_m() -> None:
    c = _cfg()
    assert math.isclose(rssi_to_range_m(-40.0, c), 1.0, rel_tol=1e-9)
    assert math.isclose(rssi_to_range_m(-60.0, c), 10.0, rel_tol=1e-9)


def test_trilaterate_recovers_position() -> None:
    c = _cfg()
    rssi = lambda d: c.tx_power_1m_dbm - 10.0 * c.path_loss_exp * math.log10(d)
    anchors = [
        RssiAnchor2D(0.0, 0.0, rssi(5.0)),
        RssiAnchor2D(6.0, 0.0, rssi(5.0)),
        RssiAnchor2D(0.0, 8.0, rssi(5.0)),
    ]
    x, y = trilaterate_2d_rssi(anchors, c)
    assert math.isclose(x, 3.0, abs_tol=1e-6)
    assert math.isclose(y, 4.0, abs_tol=1e-6)


def test_guards_reject_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        rssi_to_range_m(-40.0, RssiLogDistConfig(-40.0, 0.0))
    with pytest.raises(ValueError):
        trilaterate_2d_rssi([RssiAnchor2D(0.0, 0.0, -40.0)] * 2, _cfg())
    with pytest.raises(ValueError):
        trilaterate_2d_rssi([RssiAnchor2D(math.nan, 0.0, -40.0)] * 3, _cfg())
    collinear = [
        RssiAnchor2D(0.0, 0.0, -40.0),
        RssiAnchor2D(1.0, 0.0, -40.0),
        RssiAnchor2D(2.0, 0.0, -40.0),
    ]
    with pytest.raises(ValueError):
        trilaterate_2d_rssi(collinear, _cfg())
