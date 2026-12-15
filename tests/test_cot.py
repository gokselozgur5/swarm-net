"""Unit tests for ATAK/TAK Cursor-on-Target (CoT) XML serializer."""

from datetime import datetime, timezone
import math
import unittest
import xml.etree.ElementTree as ET

from swarm_net.cot import (
    CoTConfig,
    _clamp_lat,
    _wrap_lon,
    drone_to_cot_xml,
    local_to_wgs84,
    swarm_to_cot_xml,
    task_to_cot_xml,
)
from swarm_net.models import DroneState, Task, Vec3


class CoTSerializerTests(unittest.TestCase):
    def test_local_to_wgs84_origin_returns_config_origin(self) -> None:
        cfg = CoTConfig(origin_lat=41.0, origin_lon=29.0, origin_hae=100.0)
        lat, lon, hae = local_to_wgs84(Vec3(0.0, 0.0, 15.0), cfg)
        self.assertAlmostEqual(lat, 41.0, places=6)
        self.assertAlmostEqual(lon, 29.0, places=6)
        self.assertAlmostEqual(hae, 115.0, places=2)

    def test_drone_to_cot_xml_valid_structure(self) -> None:
        now = datetime(2026, 12, 4, 5, 0, 0, tzinfo=timezone.utc)
        drone = DroneState("d1", Vec3(10.0, 20.0, 30.0), battery=85.0, active_task_id="t1")
        root = ET.fromstring(drone_to_cot_xml(drone, now=now))
        self.assertEqual(root.attrib["uid"], "swarm-d1")
        self.assertEqual(root.attrib["type"], "a-f-A-M-F-Q")
        self.assertEqual(root.find("detail/contact").attrib["callsign"], "d1")
        self.assertIn("battery=85.0%", root.find("detail/remarks").text)

    def test_task_to_cot_xml_valid_structure(self) -> None:
        now = datetime(2026, 12, 4, 5, 0, 0, tzinfo=timezone.utc)
        task = Task("t1", Vec3(0.0, 0.0, 10.0), priority=3, assigned_to="d1")
        root = ET.fromstring(task_to_cot_xml(task, now=now))
        self.assertEqual(root.attrib["uid"], "task-t1")
        self.assertEqual(root.attrib["type"], "b-m-p-s-p-i")
        self.assertIn("assigned:d1", root.find("detail/remarks").text)

    def test_swarm_to_cot_xml_combines_drones_and_tasks(self) -> None:
        drones = [DroneState("d1", Vec3(0.0, 0.0, 10.0)), DroneState("d2", Vec3(5.0, 0.0, 10.0))]
        tasks = [Task("t1", Vec3(10.0, 10.0, 10.0))]
        events = swarm_to_cot_xml(drones, tasks=tasks)
        self.assertEqual(len(events), 3)
        self.assertTrue(all(ET.fromstring(ev).tag == "event" for ev in events))

    def test_local_to_wgs84_rejects_non_finite_inputs(self) -> None:
        cfg = CoTConfig()
        with self.assertRaises(ValueError):
            local_to_wgs84(Vec3(math.nan, 0.0, 0.0), cfg)
        with self.assertRaises(ValueError):
            local_to_wgs84(Vec3(0.0, 0.0, 0.0), CoTConfig(origin_lat=math.inf))

    def test_local_to_wgs84_clamps_lat_and_wraps_lon(self) -> None:
        cfg = CoTConfig(origin_lat=89.0, origin_lon=179.0, origin_hae=0.0)
        lat, lon, hae = local_to_wgs84(Vec3(1_000_000.0, 1_000_000.0, 5.0), cfg)
        self.assertGreaterEqual(lat, -90.0)
        self.assertLessEqual(lat, 90.0)
        self.assertGreaterEqual(lon, -180.0)
        self.assertLessEqual(lon, 180.0)
        self.assertAlmostEqual(hae, 5.0, places=2)

    def test_naive_cot_time_is_utc(self) -> None:
        naive = datetime(2026, 6, 15, 12, 0, 0)
        drone = DroneState("d1", Vec3(0.0, 0.0, 0.0))
        root = ET.fromstring(drone_to_cot_xml(drone, now=naive))
        self.assertEqual(root.attrib["time"], "2026-06-15T12:00:00.000Z")

    def test_local_to_wgs84_pole_guard_returns_finite_lon(self) -> None:
        cfg = CoTConfig(origin_lat=90.0, origin_lon=29.0, origin_hae=100.0)
        lat, lon, hae = local_to_wgs84(Vec3(10.0, 0.0, 0.0), cfg)
        self.assertTrue(math.isfinite(lat))
        self.assertTrue(math.isfinite(lon))
        self.assertTrue(math.isfinite(hae))
        self.assertEqual(lon, 29.0)

    def test_wrap_lon_stays_below_positive_180(self) -> None:
        below = math.nextafter(-180.0, -math.inf)
        lat, lon, _hae = local_to_wgs84(Vec3(0.0, 0.0, 0.0), CoTConfig(origin_lon=below))
        self.assertEqual(lon, -180.0)
        self.assertLess(lon, 180.0)
        _lat, lon_180, _hae = local_to_wgs84(Vec3(0.0, 0.0, 0.0), CoTConfig(origin_lon=180.0))
        self.assertEqual(lon_180, -180.0)

    def test_clamp_lat_rejects_nan_and_keeps_poles(self) -> None:
        with self.assertRaisesRegex(ValueError, "lat must be finite"):
            _clamp_lat(float("nan"))
        self.assertEqual(_clamp_lat(0.0), 0.0)
        self.assertEqual(_clamp_lat(90.0), 90.0)
        self.assertEqual(_clamp_lat(-90.0), -90.0)
        self.assertEqual(_clamp_lat(91.0), 90.0)
        self.assertEqual(_clamp_lat(-91.0), -90.0)

    def test_wrap_lon_rejects_non_finite_and_keeps_antimeridian(self) -> None:
        with self.assertRaisesRegex(ValueError, "lon must be finite"):
            _wrap_lon(float("nan"))
        with self.assertRaisesRegex(ValueError, "lon must be finite"):
            _wrap_lon(float("inf"))
        self.assertEqual(_wrap_lon(180.0), -180.0)
        self.assertEqual(_wrap_lon(-180.0), -180.0)
        self.assertEqual(_wrap_lon(181.0), -179.0)

    def test_in_range_cot_lon_stays_exact(self) -> None:
        self.assertEqual(_wrap_lon(0.1), 0.1)
        self.assertEqual(_wrap_lon(-0.1), -0.1)
        self.assertEqual(_wrap_lon(180.0), -180.0)
        self.assertEqual(_wrap_lon(-180.0), -180.0)
        self.assertNotEqual(_wrap_lon(0.1 + 360.0), 0.1)
