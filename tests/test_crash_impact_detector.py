import math
import pytest
from swarm_net.crash_impact_detector import CrashConfig, CrashImpactDetector, CrashReason


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        CrashImpactDetector(CrashConfig(accel_jerk_threshold_g_s=0.0))
    det = CrashImpactDetector()
    with pytest.raises(ValueError):
        det.update((math.nan, 0.0, 1.0), (0.0, 0.0, 0.0), 1.0, 0.01)
    with pytest.raises(ValueError):
        det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 1.0, 0.0)


def test_triggers_jerk_gyro_and_inversion_latch() -> None:
    det = CrashImpactDetector()
    assert not det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 1.0, 0.01)
    assert det.update((0.0, 0.0, 4.0), (0.0, 0.0, 0.0), 1.0, 0.01)
    assert det.reason == CrashReason.HIGH_G_JERK
    assert det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 1.0, 0.01)
    det.reset()
    assert not det.disarm_latched
    assert det.update((0.0, 0.0, 1.0), (30.0, 0.0, 0.0), 1.0, 0.01)
    assert det.reason == CrashReason.GYRO_SATURATION
    det.reset()
    assert not det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), -0.6, 0.2)
    assert not det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 0.5, 0.05)
    assert not det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), -0.6, 0.2)
    assert det.update((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), -0.6, 0.15)
    assert det.reason == CrashReason.SUSTAINED_INVERSION
