"""Micro-XRCE-DDS / PX4 ROS 2 Jazzy topic and trajectory setpoint adapter."""

from dataclasses import dataclass
from typing import Any

from swarm_net.models import DroneState, Vec3


@dataclass(frozen=True)
class Px4TopicConfig:
    """ROS 2 Jazzy Micro-XRCE-DDS topic names for a single PX4 vehicle."""

    namespace: str = ""

    def topic(self, suffix: str) -> str:
        """Return full /fmu/in|out/... topic path with optional namespace."""
        prefix = f"/{self.namespace.strip('/')}" if self.namespace.strip("/") else ""
        return f"{prefix}/fmu/{suffix.lstrip('/')}"

    @property
    def offboard_control_mode(self) -> str:
        return self.topic("in/offboard_control_mode")

    @property
    def trajectory_setpoint(self) -> str:
        return self.topic("in/trajectory_setpoint")

    @property
    def vehicle_local_position(self) -> str:
        return self.topic("out/vehicle_local_position")


def enu_to_ned(pos: Vec3) -> tuple[float, float, float]:
    """Convert ROS 2 ENU (x=East, y=North, z=Up) to PX4 NED (N, E, D)."""
    return (pos.y, pos.x, -pos.z)


def ned_to_enu(ned: tuple[float, float, float]) -> Vec3:
    """Convert PX4 NED (N, E, D) coordinates back to ROS 2 ENU Vec3."""
    return Vec3(x=ned[1], y=ned[0], z=-ned[2])


@dataclass(frozen=True)
class OffboardControlMode:
    """PX4 OffboardControlMode message payload."""

    timestamp: int
    position: bool = True
    velocity: bool = False
    acceleration: bool = False
    attitude: bool = False
    body_rate: bool = False

    def to_dict(self) -> dict[str, Any]:
        """Serialize to Micro-XRCE-DDS / ROS 2 dictionary payload."""
        return {
            "timestamp": self.timestamp,
            "position": self.position,
            "velocity": self.velocity,
            "acceleration": self.acceleration,
            "attitude": self.attitude,
            "body_rate": self.body_rate,
        }


@dataclass(frozen=True)
class TrajectorySetpoint:
    """PX4 TrajectorySetpoint message payload in NED frame."""

    timestamp: int
    position: tuple[float, float, float]
    yaw: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        """Serialize to Micro-XRCE-DDS / ROS 2 dictionary payload."""
        return {
            "timestamp": self.timestamp,
            "position": list(self.position),
            "yaw": self.yaw,
        }


class UxrceBridge:
    """Builds PX4 Micro-XRCE-DDS offboard messages from swarm DroneState."""

    def __init__(self, config: Px4TopicConfig | None = None) -> None:
        self.config = config or Px4TopicConfig()

    def build_offboard_mode(self, timestamp_us: int) -> dict[str, Any]:
        """Build position-controlled OffboardControlMode payload."""
        return OffboardControlMode(timestamp=timestamp_us).to_dict()

    def build_setpoint(
        self, drone: DroneState, timestamp_us: int, yaw: float = 0.0
    ) -> dict[str, Any]:
        """Convert DroneState ENU position into PX4 NED TrajectorySetpoint."""
        ned_pos = enu_to_ned(drone.position)
        return TrajectorySetpoint(
            timestamp=timestamp_us, position=ned_pos, yaw=yaw
        ).to_dict()
