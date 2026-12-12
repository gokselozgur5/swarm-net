"""Unit tests for ADS-B / RemoteID broadcast and CPA conflict alert."""

import math
import pytest

from swarm_net.adsb import (
    AdsbBroadcast,
    compute_cpa,
    decode_broadcast,
    encode_broadcast,
    evaluate_intruder,
)
from swarm_net.models import Vec3


def test_broadcast_roundtrip():
    msg = AdsbBroadcast("A1B2C3", Vec3(10.0, 20.0, 50.0), Vec3(5.0, 0.0, 0.0), 100.5, "7700")
    decoded = decode_broadcast(encode_broadcast(msg))
    assert decoded == msg


def test_cpa_head_on_critical():
    intruder = AdsbBroadcast("INT01", Vec3(100.0, 0.0, 50.0), Vec3(-10.0, 0.0, 0.0), 1.0)
    alert = evaluate_intruder(Vec3(0.0, 0.0, 50.0), Vec3(10.0, 0.0, 0.0), intruder)
    assert alert is not None
    assert alert.severity == "CRITICAL"
    assert abs(alert.time_to_cpa - 5.0) < 1e-6
    assert abs(alert.cpa_distance) < 1e-6


def test_cpa_warning_and_safe_horizon():
    intruder = AdsbBroadcast("INT02", Vec3(100.0, 35.0, 50.0), Vec3(-10.0, 0.0, 0.0), 1.0)
    alert = evaluate_intruder(Vec3(0.0, 0.0, 50.0), Vec3(10.0, 0.0, 0.0), intruder)
    assert alert is not None
    assert alert.severity == "WARNING"
    assert abs(alert.cpa_distance - 35.0) < 1e-6

    far = AdsbBroadcast("INT03", Vec3(1000.0, 0.0, 50.0), Vec3(-5.0, 0.0, 0.0), 1.0)
    assert evaluate_intruder(Vec3(0.0, 0.0, 50.0), Vec3(5.0, 0.0, 0.0), far, horizon=10.0) is None


def test_cpa_zero_relative_velocity():
    t_cpa, d_cpa = compute_cpa(Vec3(0.0, 0.0, 0.0), Vec3(5.0, 0.0, 0.0), Vec3(0.0, 12.0, 0.0), Vec3(5.0, 0.0, 0.0))
    assert t_cpa == 0.0
    assert abs(d_cpa - 12.0) < 1e-6


def test_cpa_rejects_subthreshold_relative_speed():
    own = Vec3(0, 0, 0)
    still = Vec3(0, 0, 0)
    intruder = Vec3(10, 0, 0)

    def cpa(s: float):
        return compute_cpa(own, still, intruder, Vec3(-s, 0, 0))

    assert cpa(0.0) == (0.0, 10.0)
    with pytest.raises(ValueError, match="relative speed squared must exceed 1e-9"):
        cpa(math.sqrt(1e-9))
    assert cpa(math.sqrt(1.000001e-9)) == (316227.60790307354, 1.7763568394002505e-15)
    assert cpa(1e-4) == (100000.0, 0.0)


def test_cpa_rejects_nonfinite_inputs():
    with pytest.raises(ValueError, match="finite"):
        compute_cpa(Vec3(math.nan, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="finite"):
        compute_cpa(Vec3(0.0, 0.0, 0.0), Vec3(0.0, math.inf, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))


def test_evaluate_intruder_rejects_nonfinite_warn_distance():
    own = Vec3(0.0, 0.0, 0.0)
    still = Vec3(0.0, 0.0, 0.0)
    intruder = AdsbBroadcast("x", Vec3(1000.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0)
    assert evaluate_intruder(own, still, intruder, warn_distance=50.0) is None
    with pytest.raises(ValueError, match="finite"):
        evaluate_intruder(own, still, intruder, warn_distance=float("nan"))


def test_evaluate_intruder_rejects_nonfinite_critical_distance():
    own = Vec3(0.0, 0.0, 0.0)
    still = Vec3(0.0, 0.0, 0.0)
    intruder = AdsbBroadcast("c", Vec3(5.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), 0.0)
    alert = evaluate_intruder(own, still, intruder, critical_distance=20.0)
    assert alert is not None
    assert alert.severity == "CRITICAL"
    with pytest.raises(ValueError, match="finite"):
        evaluate_intruder(own, still, intruder, critical_distance=float("nan"))


def test_evaluate_intruder_rejects_nonfinite_horizon():
    own = Vec3(0.0, 0.0, 0.0)
    still = Vec3(0.0, 0.0, 0.0)
    intruder = AdsbBroadcast("h", Vec3(100.0, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0), 0.0)
    assert evaluate_intruder(own, still, intruder, warn_distance=50.0, horizon=30.0) is None
    with pytest.raises(ValueError, match="finite"):
        evaluate_intruder(own, still, intruder, warn_distance=50.0, horizon=float("nan"))
