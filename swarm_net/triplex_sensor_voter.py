"""Triple-modular redundancy (TMR) median voter with fault isolation."""

from dataclasses import dataclass
from enum import Enum
import math


class ChannelStatus(str, Enum):
    HEALTHY = "healthy"
    SUSPECT = "suspect"
    ISOLATED = "isolated"


@dataclass(frozen=True)
class VoterConfig:
    max_deviation: float = 2.0
    fault_threshold: int = 3
    recovery_threshold: int = 5


@dataclass(frozen=True)
class VoteResult:
    value: float
    active_channels: int
    statuses: tuple[ChannelStatus, ChannelStatus, ChannelStatus]


class TriplexVoter:
    """Persistent triplex sensor voter state."""

    def __init__(self, config: VoterConfig | None = None) -> None:
        self.config = config or VoterConfig()
        if (
            not math.isfinite(self.config.max_deviation)
            or self.config.max_deviation <= 0.0
            or not math.isfinite(self.config.fault_threshold)
            or self.config.fault_threshold <= 0
            or not math.isfinite(self.config.recovery_threshold)
            or self.config.recovery_threshold <= 0
        ):
            raise ValueError("Invalid voter configuration")
        self._faults = [0, 0, 0]
        self._recoveries = [0, 0, 0]
        self._isolated = [False, False, False]

    def vote(self, samples: tuple[float, float, float] | list[float]) -> VoteResult:
        if len(samples) != 3:
            raise ValueError("Expected exactly 3 sensor samples")
        valid = sorted(s for i, s in enumerate(samples) if not self._isolated[i] and math.isfinite(s))
        if not valid:
            raise ValueError("No valid active channels available")
        n = len(valid)
        value = 0.5 * (valid[0] + valid[1]) if n == 2 else valid[n // 2]
        statuses: list[ChannelStatus] = []
        for i, s in enumerate(samples):
            if math.isfinite(s) and abs(s - value) <= self.config.max_deviation:
                self._faults[i] = 0
                if self._isolated[i]:
                    self._recoveries[i] += 1
                    if self._recoveries[i] >= self.config.recovery_threshold:
                        self._isolated[i] = False
                        self._recoveries[i] = 0
            else:
                self._recoveries[i] = 0
                self._faults[i] += 1
                if self._faults[i] >= self.config.fault_threshold:
                    self._isolated[i] = True
            statuses.append(
                ChannelStatus.ISOLATED if self._isolated[i]
                else ChannelStatus.SUSPECT if self._faults[i] > 0
                else ChannelStatus.HEALTHY
            )
        return VoteResult(value=value, active_channels=n, statuses=(statuses[0], statuses[1], statuses[2]))
