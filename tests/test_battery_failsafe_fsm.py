import math
import pytest

from swarm_net.battery_failsafe_fsm import (
    BatteryFailsafeConfig,
    BatteryFailsafeFsm,
    BatteryStage,
)


def _cfg() -> BatteryFailsafeConfig:
    return BatteryFailsafeConfig(
        warn_v=14.8,
        low_rtl_v=14.0,
        critical_land_v=13.2,
        emergency_cutoff_v=12.4,
        sag_persistence_sec=1.5,
    )


def test_rejects_invalid_configs_and_inputs() -> None:
    with pytest.raises(ValueError):
        BatteryFailsafeFsm(BatteryFailsafeConfig(math.nan, 14.0, 13.2, 12.4, 1.5))
    with pytest.raises(ValueError):
        BatteryFailsafeFsm(BatteryFailsafeConfig(14.8, 15.0, 13.2, 12.4, 1.5))
    with pytest.raises(ValueError):
        BatteryFailsafeFsm(BatteryFailsafeConfig(14.8, 14.0, 13.2, 12.4, -0.1))

    fsm = BatteryFailsafeFsm(_cfg())
    with pytest.raises(ValueError):
        fsm.update(math.inf, 0.5)
    with pytest.raises(ValueError):
        fsm.update(15.0, -0.5)


def test_transient_sag_resets_timer_without_latching() -> None:
    fsm = BatteryFailsafeFsm(_cfg())
    assert fsm.update(14.5, 1.0) == BatteryStage.NORMAL
    assert fsm.update(15.2, 0.5) == BatteryStage.NORMAL
    assert fsm.sag_timer_sec == 0.0


def test_persistent_sag_latches_monotonically_until_reset() -> None:
    fsm = BatteryFailsafeFsm(_cfg())
    assert fsm.update(13.8, 1.0) == BatteryStage.NORMAL
    assert fsm.update(13.8, 0.5) == BatteryStage.LOW_RTL
    assert fsm.update(16.0, 1.0) == BatteryStage.LOW_RTL
    assert fsm.update(12.0, 1.5) == BatteryStage.EMERGENCY_CUTOFF
    fsm.reset()
    assert fsm.stage == BatteryStage.NORMAL


def test_classify_rejects_non_finite_voltage() -> None:
    fsm = BatteryFailsafeFsm(_cfg())
    with pytest.raises(ValueError, match="voltage_v must be finite"):
        fsm.classify(math.nan)
    assert fsm.classify(15.0) == BatteryStage.NORMAL
    assert fsm.classify(12.0) == BatteryStage.EMERGENCY_CUTOFF
