"""Luhn mod-10 check-digit generator and validator for UAV asset IDs."""

from enum import Enum


class AssetTagKind(str, Enum):
    """Category of UAV fleet or ground-control asset identifier."""

    UAV_SERIAL = "uav_serial"
    BATTERY_PACK = "battery_pack"
    OPERATOR_TAG = "operator_tag"


def validate_digits(digits: str) -> None:
    """Validate that digits is non-empty and contains only ASCII decimal digits."""
    if not digits:
        raise ValueError("input must not be empty")
    if not (digits.isascii() and digits.isdigit()):
        raise ValueError("input must contain only ASCII decimal digits")


def compute_check_digit(payload: str) -> int:
    """Compute the Luhn mod-10 check digit (0..9) for a numeric payload."""
    validate_digits(payload)
    total = 0
    for idx, ch in enumerate(reversed(payload)):
        digit = int(ch)
        if idx % 2 == 0:
            doubled = digit * 2
            total += doubled - 9 if doubled > 9 else doubled
        else:
            total += digit
    return (10 - (total % 10)) % 10


def append_check_digit(payload: str) -> str:
    """Append the Luhn mod-10 check digit to payload."""
    return f"{payload}{compute_check_digit(payload)}"


def verify_check_digit(full_id: str) -> bool:
    """Verify that full_id has a valid trailing Luhn mod-10 check digit."""
    validate_digits(full_id)
    if len(full_id) < 2:
        raise ValueError("full_id must be at least 2 digits long")
    return compute_check_digit(full_id[:-1]) == int(full_id[-1])
