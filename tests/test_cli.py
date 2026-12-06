"""Unit tests for the swarm_net.cli entrypoint."""

import json
import unittest

from swarm_net.cli import build_scenario, main, run_cli


class TestCli(unittest.TestCase):
    """Verify CLI scenario execution and JSON/CoT telemetry output."""

    def test_default_json_telemetry(self) -> None:
        raw = run_cli(["--scenario", "default", "--steps", "3", "--format", "json"])
        data = json.loads(raw)
        self.assertEqual(data["total_drones"], 2)
        self.assertEqual(data["sim_time"], 3.0)
        self.assertIn("completion_rate", data)

    def test_grid_cot_export(self) -> None:
        raw = run_cli(["--scenario", "grid", "--steps", "2", "--format", "cot"])
        events = json.loads(raw)
        self.assertEqual(len(events), 4)
        self.assertEqual(events[0]["type"], "a-f-A-M-F-Q")
        self.assertIn("point", events[0])

    def test_zero_step_json_shapes(self) -> None:
        obj = json.loads(run_cli(["--steps", "0", "--format", "json"]))
        self.assertIsInstance(obj, dict)
        events = json.loads(
            run_cli(["--scenario", "grid", "--steps", "0", "--format", "cot"])
        )
        self.assertIsInstance(events, list)

    def test_negative_steps_raises(self) -> None:
        with self.assertRaises(ValueError):
            run_cli(["--steps", "-1"])

    def test_unknown_scenario_raises(self) -> None:
        with self.assertRaises(ValueError):
            build_scenario("unknown")

    def test_main_returns_zero(self) -> None:
        self.assertEqual(main(["--steps", "1"]), 0)

    def test_main_demo_returns_zero(self) -> None:
        self.assertEqual(main(["demo"]), 0)


if __name__ == "__main__":
    unittest.main()
