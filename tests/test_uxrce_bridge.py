"""Unit tests for Micro-XRCE-DDS / PX4 ROS 2 Jazzy bridge adapter."""

import unittest

from swarm_net.models import DroneState, Vec3
from swarm_net.uxrce_bridge import Px4TopicConfig, UxrceBridge, enu_to_ned, ned_to_enu


class TestPx4TopicConfigAndCoords(unittest.TestCase):
    """Verify ROS 2 Jazzy topic paths and ENU/NED conversions."""

    def test_default_topics_without_namespace(self) -> None:
        cfg = Px4TopicConfig()
        self.assertEqual(cfg.offboard_control_mode, "/fmu/in/offboard_control_mode")
        self.assertEqual(cfg.trajectory_setpoint, "/fmu/in/trajectory_setpoint")
        self.assertEqual(cfg.vehicle_local_position, "/fmu/out/vehicle_local_position")

    def test_namespaced_topics(self) -> None:
        cfg = Px4TopicConfig(namespace="/uav_1/")
        self.assertEqual(
            cfg.trajectory_setpoint, "/uav_1/fmu/in/trajectory_setpoint"
        )

    def test_enu_ned_roundtrip(self) -> None:
        enu = Vec3(x=10.0, y=25.0, z=5.0)
        ned = enu_to_ned(enu)
        self.assertEqual(ned, (25.0, 10.0, -5.0))
        self.assertEqual(ned_to_enu(ned), enu)


class TestUxrceBridgePayloads(unittest.TestCase):
    """Verify OffboardControlMode and TrajectorySetpoint payload generation."""

    def test_build_offboard_mode(self) -> None:
        bridge = UxrceBridge()
        payload = bridge.build_offboard_mode(timestamp_us=1_000_000)
        self.assertEqual(payload["timestamp"], 1_000_000)
        self.assertTrue(payload["position"])
        self.assertFalse(payload["velocity"])

    def test_build_setpoint_from_drone_state(self) -> None:
        bridge = UxrceBridge(Px4TopicConfig(namespace="uav_2"))
        drone = DroneState(drone_id="uav_2", position=Vec3(x=3.0, y=4.0, z=12.0))
        payload = bridge.build_setpoint(drone, timestamp_us=2_500_000, yaw=1.57)
        self.assertEqual(payload["timestamp"], 2_500_000)
        self.assertEqual(payload["position"], [4.0, 3.0, -12.0])
        self.assertAlmostEqual(payload["yaw"], 1.57)


if __name__ == "__main__":
    unittest.main()
