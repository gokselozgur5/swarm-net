"""ROS 2 Jazzy QoS profile and Twist/PoseStamped message adapters."""

from __future__ import annotations

import math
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

    def __post_init__(self) -> None:
        if self.depth <= 0:
            raise ValueError("QoS depth must be a positive integer")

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


def _finite_vec(values: tuple[float, ...], name: str) -> tuple[float, ...]:
    floats = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in floats):
        raise ValueError(f"{name} components must be finite")
    return floats


def twist_to_dict(
    linear: tuple[float, float, float],
    angular: tuple[float, float, float],
) -> dict[str, dict[str, float]]:
    """Convert linear and angular velocity tuples to a ROS 2 Twist dict."""
    lin = _finite_vec(linear, "linear")
    ang = _finite_vec(angular, "angular")
    return {
        "linear": {"x": lin[0], "y": lin[1], "z": lin[2]},
        "angular": {"x": ang[0], "y": ang[1], "z": ang[2]},
    }


def pose_stamped_to_dict(
    frame_id: str,
    stamp_ns: int,
    position: tuple[float, float, float],
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
) -> dict[str, Any]:
    """Convert pose components to a ROS 2 PoseStamped dict."""
    if not frame_id.strip():
        raise ValueError("frame_id must be non-empty")
    ns = int(stamp_ns)
    if ns < 0:
        raise ValueError("stamp_ns must be non-negative")
    pos = _finite_vec(position, "position")
    ori = _finite_vec(orientation, "orientation")
    sec, nanosec = divmod(ns, 1_000_000_000)
    return {
        "header": {"frame_id": frame_id, "stamp": {"sec": sec, "nanosec": nanosec}},
        "pose": {
            "position": {"x": pos[0], "y": pos[1], "z": pos[2]},
            "orientation": {"x": ori[0], "y": ori[1], "z": ori[2], "w": ori[3]},
        },
    }
