"""Bayesian search-and-rescue target probability-of-containment grid updater."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SensorModel:
    """Sensor detection and false-alarm rates."""

    p_detect: float
    p_false_alarm: float

    def validate(self) -> None:
        for name, val in (("p_detect", self.p_detect), ("p_false_alarm", self.p_false_alarm)):
            if not math.isfinite(val) or not (0.0 <= val <= 1.0):
                raise ValueError(f"{name} must be finite and in [0.0, 1.0]")


class SarProbabilityMap:
    """Uniformly initialized 2D probability-of-containment grid."""

    def __init__(self, rows: int, cols: int) -> None:
        if rows <= 0 or cols <= 0:
            raise ValueError("grid dimensions must be positive")
        self.rows = rows
        self.cols = cols
        n = rows * cols
        if n == 1:
            self.probs = [1.0]
        else:
            uniform = 1.0 / n
            head = [uniform] * (n - 1)
            self.probs = head + [1.0 - sum(head)]

    def update(self, row: int, col: int, detected: bool, sensor: SensorModel) -> None:
        sensor.validate()
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            raise ValueError("cell coordinates out of bounds")
        target_idx = row * self.cols + col
        l_target = sensor.p_detect if detected else (1.0 - sensor.p_detect)
        l_other = sensor.p_false_alarm if detected else (1.0 - sensor.p_false_alarm)
        updated = [p * (l_target if i == target_idx else l_other) for i, p in enumerate(self.probs)]
        total = sum(updated)
        if not math.isfinite(total) or total <= 0.0:
            raise ValueError("posterior probability mass collapsed to zero")
        self.probs = [p / total for p in updated]

    def highest_prob_cell(self) -> tuple[int, int, float]:
        best_idx = max(range(len(self.probs)), key=lambda i: self.probs[i])
        return best_idx // self.cols, best_idx % self.cols, self.probs[best_idx]
