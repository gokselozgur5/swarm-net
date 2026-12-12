"""Core domain models for drone swarm state and task allocation."""

from dataclasses import dataclass, field
import math
from typing import Optional, TypeAlias


_INVALID_NESTING = object()


def _is_finite_number(value: object) -> bool:
    """Return True when value is a non-bool finite int or float."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _opened_number(value: object) -> object:
    """Return a terminal value or an invalid marker for repeated container identity."""
    if not isinstance(value, (list, tuple, set, frozenset)):
        return value
    seen: set[int] = set()
    while isinstance(value, (list, tuple, set, frozenset)) and len(value) == 1:
        identity = id(value)
        if identity in seen:
            return _INVALID_NESTING
        seen.add(identity)
        value = value[0] if isinstance(value, (list, tuple)) else next(iter(value))
    return value


@dataclass(frozen=True)
class Vec3:
    """3D Cartesian coordinate in meters."""

    x: float
    y: float
    z: float

    def is_finite(self) -> bool:
        """Return True when every component is a finite number."""
        return all(_is_finite_number(value) for value in (self.x, self.y, self.z))

    def distance_to(self, other: "Vec3") -> float:
        """Return Euclidean distance to another 3D point."""
        return math.sqrt(
            (self.x - other.x) ** 2
            + (self.y - other.y) ** 2
            + (self.z - other.z) ** 2
        )


@dataclass
class Task:
    """Mission waypoint or inspection task."""

    task_id: str
    target: Vec3
    priority: int | float = 1
    assigned_to: Optional[str] = None
    completed: bool = False

    def target_is_finite(self) -> bool:
        """Return True when the target is a finite point."""
        target = self.target
        return isinstance(target, Vec3) and target.is_finite()

    def is_done(self) -> bool:
        """Return True only when the order is finished."""
        value = _opened_number(self.completed)
        if value is True:
            self.completed = True
            return True
        return False

    def order_id_is_real(self) -> bool:
        """Return True when the order id is a non-empty string."""
        value = _opened_number(self.task_id)
        if isinstance(value, str) and value:
            self.task_id = value
            return True
        return False

    def priority_is_real(self) -> bool:
        """Return True when priority is a finite number."""
        value = _opened_number(self.priority)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return False
        if not _is_finite_number(value):
            return False
        self.priority = value
        return True


BatteryReading: TypeAlias = float | list["BatteryReading"] | tuple["BatteryReading"]


@dataclass
class DroneState:
    """Telemetry and mission state of a single UAV."""

    drone_id: str
    position: Vec3
    battery: float = 100.0
    alive: bool = True
    last_heartbeat: float = 0.0
    active_task_id: Optional[str] = None
    neighbors: set[str] = field(default_factory=set)
    velocity: Vec3 = field(default_factory=lambda: Vec3(0.0, 0.0, 0.0))

    @classmethod
    def from_battery_reading(
        cls, drone_id: str, position: Vec3, reading: BatteryReading,
    ) -> "DroneState":
        """Build an observation from a finite scalar in zero or more single-item containers."""
        seen: set[int] = set()
        while isinstance(reading, (tuple, list)):
            if len(reading) != 1 or id(reading) in seen:
                raise ValueError("invalid battery reading")
            seen.add(id(reading))
            reading = reading[0]
        if isinstance(reading, bool) or not isinstance(reading, (int, float)):
            raise ValueError("invalid battery reading")
        try:
            battery = float(reading)
        except OverflowError as exc:
            raise ValueError("invalid battery reading") from exc
        if not math.isfinite(battery):
            raise ValueError("invalid battery reading")
        return cls(drone_id, position, battery=battery)

    def name_is_real(self) -> bool:
        """Return True when the drone name is a non-empty string."""
        return isinstance(self.drone_id, str) and bool(self.drone_id)

    def is_alive(self) -> bool:
        """Return True only when the alive flag is the boolean True."""
        return _opened_number(self.alive) is True

    def position_is_finite(self) -> bool:
        """Return True when position is a finite point."""
        position = self.position
        return isinstance(position, Vec3) and position.is_finite()

    def charge(self) -> float | None:
        """Return the battery reading when it is a finite number."""
        value = _opened_number(self.battery)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        try:
            reading = float(value)
        except OverflowError:
            return None
        if not math.isfinite(reading):
            return None
        return reading
