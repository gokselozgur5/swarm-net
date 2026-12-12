"""Sliding-window ARQ acknowledgement, timeout retransmit queue, and duplicate-seq filter."""

import math
from dataclasses import dataclass


@dataclass
class PendingPacket:
    seq: int
    payload_id: int
    sent_at_ms: int
    retries: int = 0


class ReliableAckWindow:
    def __init__(self, window_size: int, timeout_ms: int) -> None:
        if not math.isfinite(window_size) or window_size <= 0:
            raise ValueError("window_size must be positive")
        if not math.isfinite(timeout_ms) or timeout_ms <= 0:
            raise ValueError("timeout_ms must be positive")
        self.window_size = window_size
        self.timeout_ms = timeout_ms
        self._next_seq = 0
        self._in_flight: dict[int, PendingPacket] = {}
        self._seen_rx: set[int] = set()

    def in_flight_len(self) -> int:
        return len(self._in_flight)

    def send(self, payload_id: int, now_ms: int) -> int:
        if len(self._in_flight) >= self.window_size:
            raise RuntimeError("ack window is full")
        if not math.isfinite(now_ms):
            raise ValueError("now_ms must be finite")
        seq = self._next_seq
        self._next_seq += 1
        self._in_flight[seq] = PendingPacket(seq=seq, payload_id=payload_id, sent_at_ms=now_ms)
        return seq

    def ack(self, seq: int) -> bool:
        return self._in_flight.pop(seq, None) is not None

    def collect_retransmits(self, now_ms: int) -> list[PendingPacket]:
        if not math.isfinite(now_ms):
            raise ValueError("now_ms must be finite")
        due: list[PendingPacket] = []
        for pkt in self._in_flight.values():
            if now_ms - pkt.sent_at_ms >= self.timeout_ms:
                pkt.sent_at_ms = now_ms
                pkt.retries += 1
                due.append(pkt)
        return due

    def accept_rx(self, seq: int) -> bool:
        if seq in self._seen_rx:
            return False
        self._seen_rx.add(seq)
        return True
