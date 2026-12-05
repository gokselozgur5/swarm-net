"""Swarm NTP/PTP-style clock offset, outlier filter, and linear drift estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple

DEFAULT_MAD_SIGMA = 3.5
DEFAULT_MAX_HISTORY = 64


@dataclass(frozen=True)
class SyncExchange:
    """Four-timestamp NTP/PTP message exchange (t1=tx, t2=rx, t3=reply_tx, t4=reply_rx)."""

    t1: float
    t2: float
    t3: float
    t4: float
    peer_id: str = ""


@dataclass(frozen=True)
class ClockSample:
    """Derived clock offset and round-trip delay sample anchored at t_local."""

    t_local: float
    offset_s: float
    rtt_s: float
    peer_id: str = ""
