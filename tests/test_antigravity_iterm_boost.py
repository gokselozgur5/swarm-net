import math
import pytest

from swarm_net.antigravity_iterm_boost import AntiGravityBooster, AntiGravityConfig


def test_rejects_invalid_config_and_inputs():
    with pytest.raises(ValueError):
        AntiGravityBooster(AntiGravityConfig(cutoff_hz=0.0))
    booster = AntiGravityBooster()
    with pytest.raises(ValueError):
        booster.update(math.nan, 0.01)
    with pytest.raises(ValueError):
        booster.update(0.5, 0.0)


def test_steady_throttle_and_punch_boost_decay():
    booster = AntiGravityBooster()
    assert booster.update(0.3, 0.01) == 1.0
    assert booster.update(0.3, 0.01) == 1.0

    boosted = booster.update(0.9, 0.01)
    assert 1.0 < boosted <= 4.0

    val = boosted
    for _ in range(50):
        val = booster.update(0.9, 0.01)
    assert 1.0 <= val < boosted

    booster.reset()
    assert booster.current_boost == 1.0
