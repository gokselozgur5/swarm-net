"""RF jam-zone and deterministic packet-loss simulation."""

from dataclasses import dataclass
import math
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
        if (
            not self.center.is_finite()
            or not math.isfinite(self.radius)
            or not math.isfinite(self.peak_loss)
        ):
            raise ValueError("jam zone must be finite")
        if self.radius <= 0.0:
            return 0.0
        if not point.is_finite():
            raise ValueError("sample point must be finite")
        dist = self.center.distance_to(point)
        if not math.isfinite(dist) or dist >= self.radius:
            return 0.0
        factor = 1.0 - (dist / self.radius)
        return max(0.0, min(1.0, self.peak_loss * factor))


class JammingSimulator:
    """Evaluates combined RF jamming loss and deterministic packet drops."""

    def __init__(self, zones: Iterable[JamZone] = (), seed: int = 42) -> None:
        self.zones: List[JamZone] = list(zones)
        self._rng = random.Random(seed)

    def link_loss(self, sender: Vec3, receiver: Vec3) -> float:
        """Compute combined packet-loss probability across all jam zones."""
        survive = 1.0
        for zone in self.zones:
            endpoint_loss = max(zone.attenuation_at(sender), zone.attenuation_at(receiver))
            survive *= 1.0 - endpoint_loss
        return max(0.0, min(1.0, 1.0 - survive))

    def should_drop(self, sender: Vec3, receiver: Vec3) -> bool:
        """Return True when a packet is dropped under current jam-zone loss."""
        loss = self.link_loss(sender, receiver)
        return self._rng.random() < loss
