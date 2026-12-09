"""Unit tests for centripetal 3D Catmull-Rom spline evaluator."""

import math
import pytest

from swarm_net.catmull_rom_spline import evaluate_segment


def test_interpolates_endpoints_and_collinear_midpoint():
    p0, p1, p2, p3 = (0.0, 0.0, 0.0), (1.0, 2.0, 3.0), (2.0, 4.0, 6.0), (3.0, 6.0, 9.0)
    s0 = evaluate_segment(p0, p1, p2, p3, 0.0)
    s1 = evaluate_segment(p0, p1, p2, p3, 1.0)
    sm = evaluate_segment(p0, p1, p2, p3, 0.5)
    for i in range(3):
        assert math.isclose(s0.position[i], p1[i], abs_tol=1e-9)
        assert math.isclose(s1.position[i], p2[i], abs_tol=1e-9)
        assert math.isclose(sm.position[i], 1.5 * (i + 1), abs_tol=1e-6)
        assert math.isclose(sm.tangent[i], float(i + 1), abs_tol=1e-4)


def test_rejects_invalid_inputs():
    p, q = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        evaluate_segment(p, q, q, p, -0.1)
    with pytest.raises(ValueError):
        evaluate_segment(p, q, q, p, 1.1)
    with pytest.raises(ValueError):
        evaluate_segment(p, q, q, p, 0.5, alpha=1.5)
    with pytest.raises(ValueError):
        evaluate_segment((math.nan, 0.0, 0.0), q, q, p, 0.5)
