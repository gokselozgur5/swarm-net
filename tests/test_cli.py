"""Unit tests for the swarm_net.cli entrypoint."""

import json
import os
import subprocess
import sys
import unittest
from io import StringIO
from pathlib import Path
from unittest.mock import patch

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

    def test_invalid_dt_raises_and_positive_advances(self) -> None:
        cases = (
            ["--steps", "1", "--dt", "-1"],
            ["--steps", "1", "--dt", "nan"],
            ["--steps", "1", "--dt", "inf"],
            ["--steps", "1", "--dt=-inf"],
        )
        for argv in cases:
            with self.assertRaises(ValueError):
                run_cli(argv)
        data = json.loads(run_cli(["--steps", "2", "--dt", "0.5"]))
        json.dumps(data, allow_nan=False)
        self.assertEqual(data["sim_time"], 1.0)

    def test_invalid_dt_usage_error(self) -> None:
        with patch("sys.stderr", new_callable=StringIO) as stderr:
            with self.assertRaises(SystemExit) as caught:
                main(["--steps", "1", "--dt", "nan"])
        self.assertNotEqual(caught.exception.code, 0)
        self.assertIn("usage:", stderr.getvalue().lower())
        self.assertNotIn("Traceback", stderr.getvalue())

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

    def test_help_does_not_run_demo(self) -> None:
        for argv in (["--help"], ["demo", "--help"]):
            with patch("swarm_net.cli.run_demo") as demo:
                with patch("sys.stdout", new_callable=StringIO) as stdout:
                    with self.assertRaises(SystemExit) as caught:
                        main(argv)
            self.assertEqual(caught.exception.code, 0)
            self.assertIn("usage:", stdout.getvalue().lower())
            self.assertIn("demo", stdout.getvalue().lower())
            demo.assert_not_called()

    def test_unknown_demo_flag_does_not_run_demo(self) -> None:
        with patch("swarm_net.cli.run_demo") as demo:
            with patch("sys.stderr", new_callable=StringIO) as stderr:
                with self.assertRaises(SystemExit) as caught:
                    main(["demo", "--typo"])
        self.assertNotEqual(caught.exception.code, 0)
        self.assertIn("usage:", stderr.getvalue().lower())
        self.assertNotIn("Traceback", stderr.getvalue())
        demo.assert_not_called()

    def test_negative_steps_usage_error(self) -> None:
        root = Path(__file__).resolve().parent.parent
        env = dict(os.environ)
        env["PYTHONPATH"] = str(root)
        proc = subprocess.run(
            [sys.executable, "-m", "swarm_net", "--steps", "-1"],
            cwd=root,
            capture_output=True,
            text=True,
            check=False,
            env=env,
        )
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("usage:", proc.stderr.lower())
        self.assertNotIn("Traceback", proc.stderr + proc.stdout)


if __name__ == "__main__":
    unittest.main()
