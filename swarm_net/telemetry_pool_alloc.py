from dataclasses import dataclass


class PoolError(Exception):
    pass


@dataclass(frozen=True)
class PoolStats:
    capacity: int
    allocated: int
    free: int
    high_watermark: int
    utilization_bps: int


class TelemetryPoolAlloc:
    def __init__(self, capacity: int) -> None:
        if capacity <= 0:
            raise PoolError("capacity must be positive")
        self._capacity = capacity
        self._free_list = list(range(capacity - 1, -1, -1))
        self._in_use = [False] * capacity
        self._allocated = 0
        self._high_watermark = 0

    def allocate(self) -> int:
        if not self._free_list:
            raise PoolError("pool exhausted")
        slot = self._free_list.pop()
        self._in_use[slot] = True
        self._allocated += 1
        if self._allocated > self._high_watermark:
            self._high_watermark = self._allocated
        return slot

    def release(self, handle: int) -> None:
        if handle < 0 or handle >= self._capacity:
            raise PoolError(f"invalid handle: {handle}")
        if not self._in_use[handle]:
            raise PoolError(f"double free: {handle}")
        self._in_use[handle] = False
        self._allocated -= 1
        self._free_list.append(handle)

    def is_allocated(self, handle: int) -> bool:
        return 0 <= handle < self._capacity and self._in_use[handle]

    def stats(self) -> PoolStats:
        utilization_bps = (self._allocated * 10_000) // self._capacity
        return PoolStats(
            capacity=self._capacity,
            allocated=self._allocated,
            free=self._capacity - self._allocated,
            high_watermark=self._high_watermark,
            utilization_bps=utilization_bps,
        )
