"""Unit tests for the one-command TUI demo runner."""

import io
import unittest
import xml.etree.ElementTree as ET

from swarm_net.demo import (
    apply_demo_events,
    build_default_sim,
    format_telemetry_summary,
    render_radar_grid,
    run_demo,
)
from swarm_net.models import DroneState, Vec3


class TestDemoTui(unittest.TestCase):
    """Verify ASCII radar rendering, events, telemetry, and demo execution."""

    def test_render_radar_grid_marks_alive_and_dead(self) -> None:
        drones = {
            "uav-1": DroneState("uav-1", Vec3(0.0, 0.0, 10.0), alive=True),
            "uav-2": DroneState("uav-2", Vec3(100.0, 100.0, 10.0), alive=False),
        }
        grid = render_radar_grid(drones, width=10, height=5)
        self.assertIn("1", grid)
        self.assertIn("X", grid)
        self.assertTrue(grid.startswith("+----------+"))

    def test_render_radar_grid_rejects_world_size_below_one(self) -> None:
        drones = {"a": DroneState("a", Vec3(0.5, 0.0, 0.0))}

        def row_with_a(world_size: float) -> str:
            grid = render_radar_grid(drones, world_size=world_size)
            return next(line for line in grid.splitlines() if "A" in line)

        self.assertEqual(row_with_a(2.0), "|........A.......................|")
        self.assertEqual(row_with_a(1.0), "|................A...............|")
        for world_size in (0.5, 0.0, -1.0):
            with self.assertRaisesRegex(ValueError, "world_size must be at least 1"):
                render_radar_grid(drones, world_size=world_size)

    def test_apply_demo_events_jam_and_failover(self) -> None:
        sim = build_default_sim()
        jammed: set[str] = set()
        ev1 = apply_demo_events(sim, 3, jammed)
        self.assertEqual(len(ev1), 1)
        self.assertIn("JAMMING", ev1[0])
        self.assertFalse(sim.drones["uav-1"].alive)
        ev2 = apply_demo_events(sim, 6, jammed)
        self.assertEqual(len(ev2), 1)
        self.assertIn("FAILOVER", ev2[0])
        self.assertTrue(sim.drones["uav-1"].alive)

    def test_format_telemetry_summary_and_run_demo(self) -> None:
        sim = build_default_sim()
        summary = format_telemetry_summary(sim, ["JAMMING: test"])
        self.assertIn("ALIVE: 8/8", summary)
        self.assertIn("EVENT: JAMMING: test", summary)
        buf = io.StringIO()
        code = run_demo(steps=10, delay=0.0, stream=buf)
        self.assertEqual(code, 0)
        output = buf.getvalue()
        self.assertIn("STEP 10/10", output)
        self.assertIn("FAILOVER", output)
        self.assertIn("VISION HANDOFF", output)
        self.assertIn("=== COT XML ===", output)
        self.assertIn("=== JSON SUMMARY ===", output)

    def test_run_demo_emits_parseable_cot_xml_lines(self) -> None:
        buf = io.StringIO()
        code = run_demo(steps=1, delay=0.0, stream=buf)
        self.assertEqual(code, 0)
        output = buf.getvalue()
        cot_section = output.split("=== COT XML ===\n", 1)[1].split("\n\n=== JSON SUMMARY ===", 1)[0]
        lines = [line for line in cot_section.splitlines() if line.strip()]
        self.assertEqual(len(lines), 14)
        for line in lines:
            self.assertTrue(line.startswith("<event "))
            elem = ET.fromstring(line)
            self.assertEqual(elem.tag, "event")

    def test_transfer_claims_match_ownership_or_are_scripted(self) -> None:
        sim = build_default_sim()
        jammed: set[str] = set()
        for idx in range(1, 13):
            before = {task.task_id: task.assigned_to for task in sim.tasks.values()}
            events = apply_demo_events(sim, idx, jammed)
            sim.step(dt=1.0)
            after = {task.task_id: task.assigned_to for task in sim.tasks.values()}
            for event in events:
                lowered = event.lower()
                claims = "failover" in lowered or "handoff" in lowered
                if not claims or "scripted" in lowered:
                    continue
                moved = [
                    task_id
                    for task_id, new_owner in after.items()
                    if before[task_id] != new_owner
                    and before[task_id] is not None
                    and new_owner is not None
                    and task_id in event
                    and before[task_id] in event
                    and new_owner in event
                ]
                self.assertTrue(moved, event)


if __name__ == "__main__":
    unittest.main()
