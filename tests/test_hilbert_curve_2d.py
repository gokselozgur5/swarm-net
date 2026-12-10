"""Unit tests for 2D Hilbert curve encoder and decoder."""

import pytest

from swarm_net.hilbert_curve_2d import HilbertCurve2d


def test_rejects_invalid_order_and_bounds() -> None:
    for bad in (0, 1, 3, 6):
        with pytest.raises(ValueError):
            HilbertCurve2d(bad)

    h = HilbertCurve2d(4)
    with pytest.raises(ValueError):
        h.xy_to_d(4, 0)
    with pytest.raises(ValueError):
        h.xy_to_d(-1, 0)
    with pytest.raises(ValueError):
        h.d_to_xy(16)
    with pytest.raises(ValueError):
        h.d_to_xy(-1)


def test_roundtrip_and_unit_step_continuity() -> None:
    for n in (2, 4, 8):
        h = HilbertCurve2d(n)
        prev = h.d_to_xy(0)
        assert h.xy_to_d(*prev) == 0
        for d in range(1, h.max_distance):
            cur = h.d_to_xy(d)
            assert h.xy_to_d(*cur) == d
            assert abs(cur[0] - prev[0]) + abs(cur[1] - prev[1]) == 1
            prev = cur
