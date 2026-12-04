"""RF jam-zone and deterministic packet-loss simulation."""

from dataclasses import dataclass
import random
from typing import Iterable, List

from swarm_net.models import Vec3


@dataclass(frozen=True)
class JamZone:
    """Spherical RF jamming region with linear edge falloff."""

    zone_id: str
    center: Vec3
    radius: float
    peak_loss: float = 0.85

    def attenuation_at(self, point: Vec3) -> float:
        """Return packet-loss probability [0.0, 1.0] at the given coordinate."""
        if self.radius <= 0.0:
            return 0.0
        dist = self.center.distance_to(point)
        if dist >= self.radius:
            return 0.0
        factor = 1.0 - (dist / self.radius)
        return max(0.0, min(1.0, self.peak_loss * factor))
