"""Multi-UAV charging dock and turnaround scheduler."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class DockSchedulerConfig:
    """Configuration for turnaround duration and critical margin thresholds."""

    target_soc_pct: float = 95.0
    charge_rate_pct_per_min: float = 2.5
    landing_overhead_s: float = 20.0
    swap_takeoff_overhead_s: float = 15.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.target_soc_pct) or not 0.0 < self.target_soc_pct <= 100.0:
            raise ValueError("target_soc_pct must be in (0, 100]")
        if not math.isfinite(self.charge_rate_pct_per_min) or self.charge_rate_pct_per_min <= 0.0:
            raise ValueError("charge_rate_pct_per_min must be positive")
        if (
            not math.isfinite(self.landing_overhead_s)
            or not math.isfinite(self.swap_takeoff_overhead_s)
            or self.landing_overhead_s < 0.0
            or self.swap_takeoff_overhead_s < 0.0
        ):
            raise ValueError("overhead durations must be non-negative")


@dataclass(frozen=True)
class TurnaroundRequest:
    """Queued UAV turnaround request with priority and battery margin telemetry."""

    uav_id: str
    battery_pct: float
    reserve_margin_pct: float = 15.0
    priority: int = 0
    requested_at_s: float = 0.0
    target_soc_pct: float | None = None

    def __post_init__(self) -> None:
        if not self.uav_id.strip():
            raise ValueError("uav_id must not be empty")
        if not 0.0 <= self.battery_pct <= 100.0:
            raise ValueError("battery_pct must be in [0, 100]")
        if not 0.0 <= self.reserve_margin_pct <= 100.0:
            raise ValueError("reserve_margin_pct must be in [0, 100]")
        if self.target_soc_pct is not None and not 0.0 < self.target_soc_pct <= 100.0:
            raise ValueError("target_soc_pct must be in (0, 100]")

    @property
    def battery_margin_pct(self) -> float:
        """Return usable battery percentage above the reserve safety floor."""
        return self.battery_pct - self.reserve_margin_pct


@dataclass(frozen=True)
class TurnaroundEstimate:
    """Estimated charging and total turnaround durations for a UAV."""

    uav_id: str
    charge_time_s: float
    total_turnaround_s: float
    target_soc_pct: float


@dataclass
class PadSlot:
    """Mutable pad reservation slot tracking availability and health."""

    pad_id: str
    available_at_s: float = 0.0
    reserved_uav_id: str | None = None
    healthy: bool = True


@dataclass(frozen=True)
class PadReservation:
    """Confirmed pad slot reservation with start and ready timestamps."""

    pad_id: str
    uav_id: str
    start_s: float
    ready_at_s: float
    charge_time_s: float
    priority: int
    battery_margin_pct: float


def estimate_turnaround(
    request: TurnaroundRequest,
    cfg: DockSchedulerConfig = DockSchedulerConfig(),
) -> TurnaroundEstimate:
    """Estimate charging duration and full pad turnaround time in seconds."""
    target = (
        request.target_soc_pct
        if request.target_soc_pct is not None
        else cfg.target_soc_pct
    )
    delta_pct = max(0.0, target - request.battery_pct)
    charge_s = (delta_pct / cfg.charge_rate_pct_per_min) * 60.0
    total_s = cfg.landing_overhead_s + charge_s + cfg.swap_takeoff_overhead_s
    return TurnaroundEstimate(
        uav_id=request.uav_id,
        charge_time_s=charge_s,
        total_turnaround_s=total_s,
        target_soc_pct=target,
    )


def queue_sort_key(
    request: TurnaroundRequest,
) -> tuple[int, int, float, float, float, str]:
    """Order critical-margin UAVs first, then priority, margin, SoC, and FIFO."""
    critical_tier = 0 if request.battery_margin_pct <= 0.0 else 1
    return (
        critical_tier,
        -request.priority,
        request.battery_margin_pct,
        request.battery_pct,
        request.requested_at_s,
        request.uav_id,
    )


class DockScheduler:
    """Multi-UAV charging dock queue and pad turnaround scheduler."""

    def __init__(
        self,
        pad_ids: Sequence[str],
        config: DockSchedulerConfig = DockSchedulerConfig(),
    ) -> None:
        if not pad_ids or len(set(pad_ids)) != len(pad_ids):
            raise ValueError("pad_ids must be non-empty and unique")
        self.config = config
        self.pads: dict[str, PadSlot] = {pid: PadSlot(pad_id=pid) for pid in pad_ids}
        self._queue: list[TurnaroundRequest] = []

    def enqueue(self, request: TurnaroundRequest) -> None:
        """Queue or refresh a request unless the UAV already holds a pad."""
        if any(pad.reserved_uav_id == request.uav_id for pad in self.pads.values()):
            return
        self._queue = [req for req in self._queue if req.uav_id != request.uav_id]
        self._queue.append(request)
        self._queue.sort(key=queue_sort_key)

    def cancel(self, uav_id: str) -> bool:
        """Remove a pending UAV request from the queue if present."""
        before = len(self._queue)
        self._queue = [req for req in self._queue if req.uav_id != uav_id]
        return len(self._queue) < before

    def pending_queue(self) -> list[TurnaroundRequest]:
        """Return a snapshot of queued requests in scheduled priority order."""
        return list(self._queue)

    def set_pad_health(self, pad_id: str, healthy: bool) -> None:
        """Update operational health status for a charging pad."""
        if pad_id not in self.pads:
            raise ValueError(f"unknown pad_id: {pad_id}")
        self.pads[pad_id].healthy = healthy

    def _build_reservation(
        self, pad_id: str, req: TurnaroundRequest, start_s: float
    ) -> PadReservation:
        est = estimate_turnaround(req, self.config)
        return PadReservation(
            pad_id=pad_id,
            uav_id=req.uav_id,
            start_s=start_s,
            ready_at_s=start_s + est.total_turnaround_s,
            charge_time_s=est.charge_time_s,
            priority=req.priority,
            battery_margin_pct=req.battery_margin_pct,
        )

    def reserve_next(self, now_s: float = 0.0) -> PadReservation | None:
        """Reserve the earliest healthy idle pad for the highest-priority UAV."""
        if not math.isfinite(now_s) or now_s < 0.0:
            raise ValueError("now_s must be finite and non-negative")
        if not self._queue:
            return None
        free = [p for p in self.pads.values() if p.healthy and p.reserved_uav_id is None]
        if not free:
            return None
        pad = min(free, key=lambda p: (p.available_at_s, p.pad_id))
        req = self._queue.pop(0)
        res = self._build_reservation(pad.pad_id, req, max(now_s, pad.available_at_s))
        pad.reserved_uav_id = req.uav_id
        pad.available_at_s = res.ready_at_s
        return res

    def release_pad(self, pad_id: str, completed_at_s: float | None = None) -> None:
        """Release a pad reservation and optionally record completion time."""
        if pad_id not in self.pads:
            raise ValueError(f"unknown pad_id: {pad_id}")
        if completed_at_s is not None and not math.isfinite(completed_at_s):
            raise ValueError("completed_at_s must be finite")
        pad = self.pads[pad_id]
        pad.reserved_uav_id = None
        if completed_at_s is not None:
            pad.available_at_s = max(0.0, completed_at_s)

    def plan_turnaround_wave(self, now_s: float = 0.0) -> list[PadReservation]:
        """Forecast full multi-UAV turnaround schedule across healthy pads."""
        if not math.isfinite(now_s) or now_s < 0.0:
            raise ValueError("now_s must be finite and non-negative")
        avail = {
            pid: max(now_s, p.available_at_s)
            for pid, p in self.pads.items()
            if p.healthy
        }
        if not avail:
            return []
        plan: list[PadReservation] = []
        for req in self._queue:
            pid = min(avail, key=lambda k: (avail[k], k))
            res = self._build_reservation(pid, req, avail[pid])
            avail[pid] = res.ready_at_s
            plan.append(res)
        return plan






