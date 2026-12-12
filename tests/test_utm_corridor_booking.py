"""Unit tests for 4D UTM airspace corridor booking allocator."""

import math
import pytest

from swarm_net.utm_corridor_booking import (
    BookingConfig,
    CorridorSlot,
    book_slot,
    slots_conflict,
)


def test_rejects_nan_and_inverted_windows() -> None:
    booked: list[CorridorSlot] = []
    cfg = BookingConfig()
    with pytest.raises(ValueError):
        book_slot(booked, CorridorSlot(1, math.nan, 10.0, 50.0, 80.0), cfg)
    with pytest.raises(ValueError):
        book_slot(booked, CorridorSlot(1, 20.0, 10.0, 50.0, 80.0), cfg)
    with pytest.raises(ValueError):
        book_slot(booked, CorridorSlot(1, 0.0, 10.0, 90.0, 80.0), cfg)


def test_detects_conflict_and_allows_separated_slots() -> None:
    booked: list[CorridorSlot] = []
    cfg = BookingConfig(min_sep_s=5.0, min_alt_sep_m=10.0)
    book_slot(booked, CorridorSlot(1, 0.0, 20.0, 50.0, 80.0), cfg)
    with pytest.raises(RuntimeError):
        book_slot(booked, CorridorSlot(1, 22.0, 30.0, 60.0, 90.0), cfg)
    book_slot(booked, CorridorSlot(1, 25.0, 35.0, 60.0, 90.0), cfg)
    book_slot(booked, CorridorSlot(2, 0.0, 20.0, 50.0, 80.0), cfg)
    assert len(booked) == 3


def test_slots_conflict_rejects_non_finite_separation() -> None:
    a = CorridorSlot(1, 0.0, 20.0, 100.0, 150.0)
    b = CorridorSlot(1, 5.0, 25.0, 110.0, 140.0)
    assert slots_conflict(a, b, BookingConfig(min_sep_s=5.0, min_alt_sep_m=10.0))
    with pytest.raises(ValueError, match="separation values must be finite"):
        slots_conflict(a, b, BookingConfig(min_sep_s=float("nan"), min_alt_sep_m=10.0))
    with pytest.raises(ValueError, match="separation values must be finite"):
        slots_conflict(a, b, BookingConfig(min_sep_s=5.0, min_alt_sep_m=float("nan")))
    with pytest.raises(ValueError, match="separation values must be finite"):
        slots_conflict(a, b, BookingConfig(min_sep_s=float("inf"), min_alt_sep_m=10.0))


def test_slots_conflict_rejects_negative_time_separation() -> None:
    a = CorridorSlot(1, 0, 10, 0, 100)
    b = CorridorSlot(1, 10.5, 20, 0, 100)
    assert slots_conflict(a, b, BookingConfig(min_sep_s=1.0, min_alt_sep_m=10.0))
    assert slots_conflict(a, b, BookingConfig(min_sep_s=0.0, min_alt_sep_m=10.0)) is False
    with pytest.raises(ValueError, match="min_sep_s must be non-negative"):
        slots_conflict(a, b, BookingConfig(min_sep_s=-1.0, min_alt_sep_m=10.0))


def test_slots_conflict_rejects_negative_altitude_separation() -> None:
    c = CorridorSlot(1, 0, 10, 0, 100)
    d = CorridorSlot(1, 0, 10, 110, 200)
    assert slots_conflict(c, d, BookingConfig(min_sep_s=5.0, min_alt_sep_m=20.0))
    assert slots_conflict(c, d, BookingConfig(min_sep_s=5.0, min_alt_sep_m=0.0)) is False
    with pytest.raises(ValueError, match="min_alt_sep_m must be non-negative"):
        slots_conflict(c, d, BookingConfig(min_sep_s=5.0, min_alt_sep_m=-1.0))
