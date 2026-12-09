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
