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
