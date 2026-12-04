"""ROS 2 Jazzy QoS profile and Twist/PoseStamped message adapters."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any


class QoSReliability(str, Enum):
    RELIABLE = "RELIABLE"
    BEST_EFFORT = "BEST_EFFORT"


class QoSDurability(str, Enum):
    VOLATILE = "VOLATILE"
    TRANSIENT_LOCAL = "TRANSIENT_LOCAL"


@dataclass(frozen=True)
class JazzyQoSProfile:
    """Minimal ROS 2 Jazzy QoS profile descriptor."""

    reliability: QoSReliability = QoSReliability.RELIABLE
    durability: QoSDurability = QoSDurability.VOLATILE
    depth: int = 10

    def to_dict(self) -> dict[str, Any]:
        return {
            "distro": "jazzy",
            "reliability": self.reliability.value,
            "durability": self.durability.value,
            "history": "KEEP_LAST",
            "depth": self.depth,
        }


DEFAULT_TELEMETRY_QOS = JazzyQoSProfile(
    reliability=QoSReliability.BEST_EFFORT,
    durability=QoSDurability.VOLATILE,
    depth=5,
)


def twist_to_dict(
    linear: tuple[float, float, float],
    angular: tuple[float, float, float],
) -> dict[str, dict[str, float]]:
    """Convert linear and angular velocity tuples to a ROS 2 Twist dict."""
    return {
        "linear": {"x": float(linear[0]), "y": float(linear[1]), "z": float(linear[2])},
        "angular": {"x": float(angular[0]), "y": float(angular[1]), "z": float(angular[2])},
    }


def pose_stamped_to_dict(
    frame_id: str,
    stamp_ns: int,
    position: tuple[float, float, float],
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
) -> dict[str, Any]:
    """Convert pose components to a ROS 2 PoseStamped dict."""
    sec, nanosec = divmod(int(stamp_ns), 1_000_000_000)
    return {
        "header": {"frame_id": frame_id, "stamp": {"sec": sec, "nanosec": nanosec}},
        "pose": {
            "position": {"x": float(position[0]), "y": float(position[1]), "z": float(position[2])},
            "orientation": {
                "x": float(orientation[0]),
                "y": float(orientation[1]),
                "z": float(orientation[2]),
                "w": float(orientation[3]),
            },
        },
    }
