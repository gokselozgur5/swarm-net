"""Unit tests for swarm_net.stall_envelope_guard."""

import math
import pytest

from swarm_net.stall_envelope_guard import StallEnvelopeConfig, evaluate_stall_envelope


def test_level_flight_matches_1g_stall_speed() -> None:
    cfg = StallEnvelopeConfig()
    st = evaluate_stall_envelope(cfg, airspeed_mps=20.0, bank_rad=0.0)
    assert st.load_factor == pytest.approx(1.0)
    assert st.stall_speed_mps == pytest.approx(12.0)
    assert st.min_safe_airspeed_mps == pytest.approx(15.0)
    assert st.margin_mps == pytest.approx(5.0)
    assert not st.in_envelope_violation


def test_sixty_deg_bank_doubles_load_factor_and_triggers_violation() -> None:
    cfg = StallEnvelopeConfig()
    st = evaluate_stall_envelope(cfg, airspeed_mps=20.0, bank_rad=math.pi / 3.0)
    assert st.load_factor == pytest.approx(2.0)
    assert st.stall_speed_mps == pytest.approx(12.0 * math.sqrt(2.0))
    assert st.in_envelope_violation


@pytest.mark.parametrize("airspeed,bank", [(math.nan, 0.0), (-1.0, 0.0), (20.0, 1.3)])
def test_rejects_invalid_inputs(airspeed: float, bank: float) -> None:
    cfg = StallEnvelopeConfig()
    with pytest.raises(ValueError):
        evaluate_stall_envelope(cfg, airspeed_mps=airspeed, bank_rad=bank)
