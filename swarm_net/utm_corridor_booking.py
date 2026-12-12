"""4D UTM airspace corridor reservation and conflict-free time-slot allocator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CorridorSlot:
    corridor_id: int
    start_s: float
    end_s: float
    min_alt_m: float
    max_alt_m: float


@dataclass(frozen=True)
class BookingConfig:
    min_sep_s: float = 5.0
    min_alt_sep_m: float = 10.0


def validate_slot(slot: CorridorSlot) -> None:
    vals = (slot.start_s, slot.end_s, slot.min_alt_m, slot.max_alt_m)
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("Slot values must be finite")
    if slot.end_s <= slot.start_s or slot.max_alt_m <= slot.min_alt_m:
        raise ValueError("Invalid time or altitude window")


def slots_conflict(a: CorridorSlot, b: CorridorSlot, cfg: BookingConfig) -> bool:
    if a.corridor_id != b.corridor_id:
        return False
    if not (math.isfinite(cfg.min_sep_s) and math.isfinite(cfg.min_alt_sep_m)):
        raise ValueError("Config separation values must be finite")
    if cfg.min_sep_s < 0.0:
        raise ValueError("min_sep_s must be non-negative")
    if cfg.min_alt_sep_m < 0.0:
        raise ValueError("min_alt_sep_m must be non-negative")
    sep_t = max(cfg.min_sep_s, 0.0)
    sep_a = max(cfg.min_alt_sep_m, 0.0)
    time_overlap = a.start_s < b.end_s + sep_t and b.start_s < a.end_s + sep_t
    alt_overlap = a.min_alt_m < b.max_alt_m + sep_a and b.min_alt_m < a.max_alt_m + sep_a
    return time_overlap and alt_overlap


def book_slot(existing: list[CorridorSlot], candidate: CorridorSlot, cfg: BookingConfig) -> None:
    validate_slot(candidate)
    if not (math.isfinite(cfg.min_sep_s) and math.isfinite(cfg.min_alt_sep_m)):
        raise ValueError("Config separation values must be finite")
    if any(slots_conflict(s, candidate, cfg) for s in existing):
        raise RuntimeError("Corridor slot conflict")
    existing.append(candidate)
