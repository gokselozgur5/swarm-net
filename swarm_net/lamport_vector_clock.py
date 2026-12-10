"""Distributed fixed-size vector clock for swarm event ordering."""

from __future__ import annotations

from enum import Enum


class CausalOrder(str, Enum):
    EQUAL = "equal"
    BEFORE = "before"
    AFTER = "after"
    CONCURRENT = "concurrent"


class LamportVectorClock:
    """Fixed-size vector clock supporting tick, merge, and causal compare."""

    def __init__(self, num_nodes: int) -> None:
        if num_nodes <= 0:
            raise ValueError("num_nodes must be positive")
        self._clocks: list[int] = [0] * num_nodes

    @property
    def clocks(self) -> tuple[int, ...]:
        return tuple(self._clocks)

    def _check_node(self, node_id: int) -> None:
        if not 0 <= node_id < len(self._clocks):
            raise IndexError(f"node_id {node_id} out of bounds for {len(self._clocks)} nodes")

    def _check_len(self, other: LamportVectorClock) -> None:
        if len(self._clocks) != len(other._clocks):
            raise ValueError(f"length mismatch: {len(self._clocks)} != {len(other._clocks)}")

    def tick(self, node_id: int) -> int:
        self._check_node(node_id)
        self._clocks[node_id] += 1
        return self._clocks[node_id]

    def merge(self, other: LamportVectorClock) -> None:
        self._check_len(other)
        for idx, val in enumerate(other._clocks):
            if val > self._clocks[idx]:
                self._clocks[idx] = val

    def compare(self, other: LamportVectorClock) -> CausalOrder:
        self._check_len(other)
        has_less = any(a < b for a, b in zip(self._clocks, other._clocks))
        has_greater = any(a > b for a, b in zip(self._clocks, other._clocks))
        if not has_less and not has_greater:
            return CausalOrder.EQUAL
        if has_less and not has_greater:
            return CausalOrder.BEFORE
        if has_greater and not has_less:
            return CausalOrder.AFTER
        return CausalOrder.CONCURRENT
