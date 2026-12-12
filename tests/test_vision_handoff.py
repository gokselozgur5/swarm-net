"""Unit tests for vision detection handoff and autonomous drone tasking."""

from datetime import datetime, timezone
import unittest
import xml.etree.ElementTree as ET

import pytest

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

    def test_select_nearest_drone_skips_nan_position_and_invalid_state(self) -> None:
        nan = float("nan")
        drones = {
            "uav-lost": DroneState("uav-lost", Vec3(nan, nan, nan), battery=90.0),
            "uav-fake-alive": DroneState("uav-fake-alive", Vec3(0.5, 0.0, 0.0), alive="false", battery=90.0),  # type: ignore[arg-type]
            "uav-wrapped-bat": DroneState("uav-wrapped-bat", Vec3(20.0, 0.0, 0.0), battery=[90.0]),  # type: ignore[arg-type]
            "uav-near": DroneState("uav-near", Vec3(1.0, 0.0, 10.0), battery=90.0),
        }
        chosen = select_nearest_drone(Vec3(0.0, 0.0, 0.0), drones)
        self.assertIsNotNone(chosen)
        self.assertEqual(chosen.drone_id, "uav-near")


class VisionHandoffPipelineTests(unittest.TestCase):
    """Tests for end-to-end vision detection handoff and CoT alert generation."""

    def test_process_detection_assigns_nearest_drone_and_emits_cot(self) -> None:
        pipeline = VisionHandoffPipeline(HandoffConfig(min_confidence=0.7))
        drones = {
            "uav-1": DroneState("uav-1", Vec3(100.0, 0.0, 10.0), battery=80.0),
            "uav-2": DroneState("uav-2", Vec3(15.0, 0.0, 10.0), battery=75.0),
        }
        detection = VisionDetection("det-99", "intruder", 0.91, Vec3(10.0, 0.0, 0.0), "uav-1")
        now = datetime(2026, 12, 4, 8, 0, 0, tzinfo=timezone.utc)

        result = pipeline.process_detection(detection, drones, now=now)

        self.assertTrue(result.accepted)
        self.assertEqual(result.assigned_drone_id, "uav-2")
        self.assertEqual(drones["uav-2"].active_task_id, "vision-det-99")
        self.assertIsNotNone(result.cot_xml)
        root = ET.fromstring(result.cot_xml)
        self.assertEqual(root.attrib["uid"], "task-vision-det-99")

    def test_process_batch_rejects_low_confidence_and_exhausted_fleet(self) -> None:
        pipeline = VisionHandoffPipeline(HandoffConfig(min_confidence=0.75))
        drones = {"uav-1": DroneState("uav-1", Vec3(5.0, 0.0, 0.0), battery=90.0)}
        detections = [
            VisionDetection("d-low", "debris", 0.5, Vec3(1.0, 0.0, 0.0), "uav-0"),
            VisionDetection("d-ok", "person", 0.9, Vec3(2.0, 0.0, 0.0), "uav-0"),
            VisionDetection("d-none", "vehicle", 0.95, Vec3(3.0, 0.0, 0.0), "uav-0"),
        ]
        results = pipeline.process_batch(detections, drones)
        self.assertEqual([r.reason for r in results], ["below_confidence_threshold", "assigned", "no_eligible_drone"])

    def test_process_detection_rejects_nan_confidence_and_non_finite_target(self) -> None:
        nan = float("nan")
        pipeline = VisionHandoffPipeline(HandoffConfig(min_confidence=0.65))
        drones = {"uav-1": DroneState("uav-1", Vec3(1.0, 0.0, 0.0), battery=90.0)}
        nan_conf = VisionDetection("d-nan", "person", nan, Vec3(1.0, 0.0, 0.0), "uav-0")
        nan_target = VisionDetection("d-tgt", "person", 0.9, Vec3(nan, 0.0, 0.0), "uav-0")
        self.assertFalse(pipeline.process_detection(nan_conf, drones).accepted)
        self.assertFalse(pipeline.process_detection(nan_target, drones).accepted)

    def test_process_detection_rejects_nan_min_confidence(self) -> None:
        nan = float("nan")
        pipeline = VisionHandoffPipeline(HandoffConfig(min_confidence=nan))
        drones = {"uav-1": DroneState("uav-1", Vec3(1.0, 0.0, 0.0), battery=90.0)}
        valid = VisionDetection("d-ok", "person", 0.9, Vec3(1.0, 0.0, 0.0), "uav-0")
        with self.assertRaises(ValueError):
            pipeline.process_detection(valid, drones)
        self.assertEqual(filter_detections([valid], min_confidence=nan), [])

    def test_filter_detections_rejects_infinite_confidence(self) -> None:
        inf_det = VisionDetection("d-inf", "vehicle", float("inf"), Vec3(1.0, 2.0, 0.0), "s1")
        valid = VisionDetection("d-ok", "vehicle", 0.8, Vec3(1.0, 2.0, 0.0), "s1")
        self.assertEqual(filter_detections([inf_det, valid], min_confidence=0.5), [valid])


def test_process_detection_rejects_non_finite_min_confidence() -> None:
    detection = VisionDetection("1", "car", 0.9, Vec3(0.0, 0.0, 0.0), "src")
    drones = {"a": DroneState("a", Vec3(1.0, 0.0, 0.0), battery=50.0)}
    finite = VisionHandoffPipeline(HandoffConfig())
    result = finite.process_detection(detection, drones)
    assert result.accepted is True
    assert result.assigned_drone_id == "a"
    assert result.reason == "assigned"
    broken = VisionHandoffPipeline(HandoffConfig(min_confidence=float("nan")))
    with pytest.raises(ValueError):
        broken.process_detection(detection, drones)


def test_select_nearest_drone_rejects_non_finite_min_battery() -> None:
    drone = DroneState("a", Vec3(1.0, 0.0, 0.0), battery=50.0)
    drones = {"a": drone}
    target = Vec3(0.0, 0.0, 0.0)
    chosen = select_nearest_drone(target, drones, 20.0)
    assert chosen is not None
    assert chosen.drone_id == "a"
    with pytest.raises(ValueError):
        select_nearest_drone(target, drones, float("nan"))
