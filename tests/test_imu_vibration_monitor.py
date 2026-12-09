import math
import pytest

from swarm_net.imu_vibration_monitor import VibrationConfig, VibrationMonitor


def _cfg() -> VibrationConfig:
    return VibrationConfig(window_size=4, rms_warn_mps2=5.0, clip_limit_mps2=16.0)


def test_rejects_invalid_config_and_nan_sample() -> None:
    with pytest.raises(ValueError):
        VibrationMonitor(VibrationConfig(window_size=0, rms_warn_mps2=5.0, clip_limit_mps2=16.0))
    with pytest.raises(ValueError):
        VibrationMonitor(VibrationConfig(window_size=4, rms_warn_mps2=math.nan, clip_limit_mps2=16.0))
    mon = VibrationMonitor(_cfg())
    with pytest.raises(ValueError):
        mon.push_sample((0.0, math.nan, 0.0))


def test_computes_rms_and_imbalance_alert() -> None:
    mon = VibrationMonitor(_cfg())
    assert mon.status().sample_count == 0
    mon.push_sample((3.0, 4.0, 0.0))
    st = mon.push_sample((3.0, 4.0, 0.0))
    assert math.isclose(st.rms_total, 5.0, rel_tol=1e-9)
    assert st.imbalance_alert is True
    assert st.clipping_alert is False


def test_detects_clipping_and_evicts_old_samples() -> None:
    mon = VibrationMonitor(_cfg())
    mon.push_sample((16.5, 0.0, 0.0))
    assert mon.status().clipping_alert is True
    for _ in range(4):
        mon.push_sample((0.1, 0.1, 0.1))
    assert mon.status().clipping_alert is False
    mon.reset()
    assert mon.status().sample_count == 0
