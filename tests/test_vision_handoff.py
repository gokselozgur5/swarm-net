"""Unit tests for vision detection handoff and autonomous drone tasking."""

from datetime import datetime, timezone
import unittest
import xml.etree.ElementTree as ET

from swarm_net.models import DroneState, Vec3
from swarm_net.vision_handoff import (
    HandoffConfig,
    VisionDetection,
    VisionHandoffPipeline,
    filter_detections,
    select_nearest_drone,
)


class VisionHandoffHelperTests(unittest.TestCase):
    """Tests for confidence filtering and nearest-drone selection."""

    def test_filter_detections_drops_low_confidence(self) -> None:
        detections = [
            VisionDetection("d1", "person", 0.4, Vec3(10.0, 0.0, 0.0), "uav-0"),
            VisionDetection("d2", "vehicle", 0.8, Vec3(20.0, 0.0, 0.0), "uav-0"),
        ]
        filtered = filter_detections(detections, min_confidence=0.65)
        self.assertEqual([d.detection_id for d in filtered], ["d2"])

    def test_select_nearest_drone_skips_busy_dead_and_low_battery(self) -> None:
        drones = {
            "uav-dead": DroneState("uav-dead", Vec3(1.0, 0.0, 0.0), alive=False),
            "uav-low": DroneState("uav-low", Vec3(2.0, 0.0, 0.0), battery=10.0),
            "uav-busy": DroneState("uav-busy", Vec3(3.0, 0.0, 0.0), active_task_id="t1"),
            "uav-far": DroneState("uav-far", Vec3(50.0, 0.0, 0.0), battery=90.0),
            "uav-near": DroneState("uav-near", Vec3(12.0, 0.0, 0.0), battery=85.0),
        }
        chosen = select_nearest_drone(Vec3(0.0, 0.0, 0.0), drones, min_battery=20.0)
        self.assertIsNotNone(chosen)
        self.assertEqual(chosen.drone_id, "uav-near")
