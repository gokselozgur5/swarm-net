"""Unit tests for DS-TWR UWB clock-drift compensated estimator."""

import math
from swarm_net.uwb_twr_clock_drift import (
    SPEED_OF_LIGHT_MPS,
    DsTwrDelays,
    UwbTwrConfig,
    estimate_distance_m,
    estimate_tof_s,
)


def test_nominal_and_drifted_ranging() -> None:
    tof = 15.0 / SPEED_OF_LIGHT_MPS
    d_a = 1.0 + 20e-6
    d_b = 1.0 - 15e-6
    reply1 = 500e-6
    reply2 = 450e-6
    delays = DsTwrDelays(
        t_round1_s=(2.0 * tof + reply1) * d_a,
        t_reply1_s=reply1 * d_b,
        t_round2_s=(2.0 * tof + reply2) * d_b,
        t_reply2_s=reply2 * d_a,
    )
    dist = estimate_distance_m(delays, UwbTwrConfig())
    assert dist is not None
    assert abs(dist - 15.0) < 1e-3


def test_rejects_invalid_delays() -> None:
    for bad_val in (math.nan, math.inf, -1.0):
        delays = DsTwrDelays(bad_val, 1e-3, 1e-3, 1e-3)
        assert estimate_tof_s(delays) is None
    assert estimate_tof_s(DsTwrDelays(0.0, 0.0, 0.0, 0.0)) is None
