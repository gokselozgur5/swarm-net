"""CLI entrypoint for running swarm-net scenarios and exporting telemetry."""

import argparse
from dataclasses import asdict
import json
import sys
from typing import Any, Dict, List, Optional, Union

from swarm_net.demo import run_demo
from swarm_net.models import DroneState, Task, Vec3
from swarm_net.sim import SwarmSimulation
from swarm_net.telemetry import compute_telemetry, export_cot_events


def build_scenario(name: str) -> SwarmSimulation:
    """Create a SwarmSimulation for a named built-in scenario."""
    if name == "default":
        drones: Dict[str, DroneState] = {
            "d1": DroneState("d1", Vec3(0.0, 0.0, 10.0)),
            "d2": DroneState("d2", Vec3(20.0, 0.0, 10.0)),
        }
        tasks: Dict[str, Task] = {
            "t1": Task("t1", Vec3(50.0, 0.0, 10.0), priority=1),
            "t2": Task("t2", Vec3(0.0, 50.0, 10.0), priority=2),
        }
        return SwarmSimulation(drones=drones, tasks=tasks)
    if name == "grid":
        drones = {
            f"d{i}": DroneState(f"d{i}", Vec3(float(i * 15), 0.0, 10.0))
            for i in range(4)
        }
        tasks = {
            f"t{i}": Task(f"t{i}", Vec3(float(i * 15), 40.0, 10.0), priority=1)
            for i in range(4)
        }
        return SwarmSimulation(drones=drones, tasks=tasks)
    raise ValueError(f"Unknown scenario: {name}")


def build_parser() -> argparse.ArgumentParser:
    """Create the argument parser for the swarm-net CLI."""
    parser = argparse.ArgumentParser(
        prog="swarm-net",
        description="Run swarm-net scenarios and export JSON or CoT telemetry.",
    )
    parser.add_argument(
        "--scenario",
        choices=("default", "grid"),
        default="default",
        help="Built-in scenario name to execute.",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=5,
        help="Number of simulation steps to run.",
    )
    parser.add_argument(
        "--dt",
        type=float,
        default=1.0,
        help="Time delta per simulation step in seconds.",
    )
    parser.add_argument(
        "--format",
        choices=("json", "cot"),
        default="json",
        help="Output format for telemetry export.",
    )
    commands = parser.add_subparsers(dest="command")
    commands.add_parser("demo", help="Run the ASCII radar and telemetry demo.")
    return parser


def run_cli(argv: Optional[List[str]] = None) -> str:
    """Execute a scenario from CLI arguments and return formatted output."""
    args = build_parser().parse_args(argv)
    if args.steps < 0:
        raise ValueError("steps must be non-negative")
    sim = build_scenario(args.scenario)
    for _ in range(args.steps):
        sim.step(dt=args.dt)
    payload: Union[Dict[str, Any], List[Dict[str, Any]]]
    if args.format == "cot":
        payload = export_cot_events(sim)
    else:
        payload = asdict(compute_telemetry(sim))
    return json.dumps(payload, indent=2)


def main(argv: Optional[List[str]] = None) -> int:
    """CLI entrypoint printing formatted telemetry or running the demo."""
    parser = build_parser()
    parsed = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(parsed)
    if args.command == "demo":
        return run_demo()
    try:
        text = run_cli(parsed)
    except ValueError as exc:
        parser.error(str(exc))
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
