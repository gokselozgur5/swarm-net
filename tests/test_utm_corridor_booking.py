"""Unit tests for 4D UTM airspace corridor booking allocator."""

import math
import pytest

from swarm_net.utm_corridor_booking import (
    BookingConfig,
    CorridorSlot,
    book_slot,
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
