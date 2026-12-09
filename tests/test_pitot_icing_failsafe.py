"""Unit tests for pitot_icing_failsafe."""

import math
import pytest
from swarm_net.pitot_icing_failsafe import (
    PitotFailsafeConfig,
    PitotIcingFailsafe,
    PitotStatus,
)


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        PitotIcingFailsafe(PitotFailsafeConfig(residual_threshold_mps=0.0))
    fs = PitotIcingFailsafe()
    with pytest.raises(ValueError):
        fs.update(math.nan, (10.0, 0.0), (0.0, 0.0))
    with pytest.raises(ValueError):
        fs.update(-1.0, (10.0, 0.0), (0.0, 0.0))
    with pytest.raises(ValueError):
        fs.update(10.0, (math.inf, 0.0), (0.0, 0.0))


def test_icing_detection_fallback_and_recovery() -> None:
    cfg = PitotFailsafeConfig(residual_threshold_mps=3.0, trigger_count=2, recovery_count=2, min_airspeed_mps=5.0)
    fs = PitotIcingFailsafe(cfg)
    ok = fs.update(14.5, (15.0, 0.0), (0.0, 0.0))
    assert ok.status == PitotStatus.HEALTHY
    assert not ok.using_fallback

    s1 = fs.update(2.0, (15.0, 0.0), (0.0, 0.0))
    assert s1.status == PitotStatus.SUSPECTED_ICING
    s2 = fs.update(2.0, (15.0, 0.0), (0.0, 0.0))
    assert s2.status == PitotStatus.BLOCKED_FALLBACK
    assert s2.using_fallback
    assert s2.airspeed_mps == pytest.approx(15.0)

    assert fs.update(15.0, (15.0, 0.0), (0.0, 0.0)).status == PitotStatus.BLOCKED_FALLBACK
    rec = fs.update(15.0, (15.0, 0.0), (0.0, 0.0))
    assert rec.status == PitotStatus.HEALTHY
    assert not rec.using_fallback
