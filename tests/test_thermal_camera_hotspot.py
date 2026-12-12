import math
import pytest

from swarm_net.thermal_camera_hotspot import detect_hotspot


def test_rejects_invalid_frames() -> None:
    with pytest.raises(ValueError):
        detect_hotspot([], 0, 0)
    with pytest.raises(ValueError):
        detect_hotspot([20.0, 30.0], 2, 2)
    with pytest.raises(ValueError):
        detect_hotspot([20.0, math.nan], 2, 1)


def test_returns_none_below_threshold() -> None:
    assert detect_hotspot([20.0, 30.0, 40.0, 49.9], 2, 2, threshold_c=50.0) is None


def test_computes_weighted_centroid() -> None:
    spot = detect_hotspot([20.0, 60.0, 20.0, 70.0], 2, 2, threshold_c=50.0)
    assert spot is not None
    assert spot.pixel_count == 2
    assert spot.max_temp_c == 70.0
    assert spot.centroid_x == pytest.approx(1.0)
    assert spot.centroid_y == pytest.approx(20.0 / 30.0)


def test_rejects_hotspot_excess_below_weight_floor() -> None:
    warm = detect_hotspot([40.0, 60.0], 2, 1)
    assert warm is not None
    assert warm.centroid_x == 1.0
    assert warm.pixel_count == 1

    near = detect_hotspot([40.0, 50.0 + 1e-8], 2, 1)
    assert near is not None
    assert near.centroid_x == 1.0
    assert near.pixel_count == 1

    message = "hotspot excess must be at least 1e-9"
    with pytest.raises(ValueError, match=message):
        detect_hotspot([50.0, 50.0 + 1e-8], 2, 1)
    with pytest.raises(ValueError, match=message):
        detect_hotspot([40.0, 50.0], 2, 1)
    with pytest.raises(ValueError, match=message):
        detect_hotspot([40.0, 50.0 + 1e-12], 2, 1)
