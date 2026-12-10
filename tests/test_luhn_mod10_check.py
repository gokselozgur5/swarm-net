"""Unit tests for swarm_net.luhn_mod10_check."""

import pytest

from swarm_net.luhn_mod10_check import (
    AssetTagKind,
    append_check_digit,
    compute_check_digit,
    verify_check_digit,
)


def test_known_luhn_vectors() -> None:
    assert compute_check_digit("7992739871") == 3
    assert append_check_digit("7992739871") == "79927398713"
    assert verify_check_digit("79927398713") is True
    assert verify_check_digit("79927398714") is False


def test_asset_tag_roundtrip() -> None:
    assert AssetTagKind.UAV_SERIAL.value == "uav_serial"
    tagged = append_check_digit("40021985")
    assert verify_check_digit(tagged) is True


def test_validation_errors() -> None:
    with pytest.raises(ValueError, match="empty"):
        compute_check_digit("")
    with pytest.raises(ValueError, match="ASCII decimal"):
        compute_check_digit("12A4")
    with pytest.raises(ValueError, match="at least 2 digits"):
        verify_check_digit("5")
