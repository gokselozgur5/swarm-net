import math
import pytest

from swarm_net.task_watchdog_bank import TaskWatchdogBank


def test_register_guards() -> None:
    bank = TaskWatchdogBank()
    with pytest.raises(ValueError):
        bank.register(0, 0.0, 1.0)
    with pytest.raises(ValueError):
        bank.register(0, math.nan, 1.0)
    with pytest.raises(ValueError):
        bank.register(0, 1.0, math.inf)
    with pytest.raises(ValueError):
        bank.register(64, 1.0, 0.0)
    bank.register(0, 0.5, 10.0)
    with pytest.raises(ValueError):
        bank.register(0, 0.5, 10.0)


def test_pet_and_expiry_bitmask() -> None:
    bank = TaskWatchdogBank()
    bank.register(0, 1.0, 0.0)
    bank.register(3, 2.0, 0.0)
    assert bank.evaluate_expired(1.5) == (1 << 0)
    assert not bank.all_healthy()
    bank.pet(0, 1.6)
    assert bank.evaluate_expired(1.8) == 0
    assert bank.all_healthy()
    with pytest.raises(KeyError):
        bank.pet(9, 1.8)
