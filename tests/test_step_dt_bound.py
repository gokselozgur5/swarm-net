"""Reject a time step that one-second slices cannot shrink."""

import signal
import unittest
from io import StringIO
from unittest.mock import patch

from swarm_net.cli import main
from swarm_net.models import DroneState, Vec3
from swarm_net.sim import SwarmSimulation


def _bounded(call):
    """Stop the call if it is still running after two seconds."""

    def expire(signum, frame):
        raise TimeoutError("step hung")

    previous = signal.signal(signal.SIGALRM, expire)
    signal.setitimer(signal.ITIMER_REAL, 2.0)
    try:
        return call()
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.0)
        signal.signal(signal.SIGALRM, previous)


class TestStepDtBound(unittest.TestCase):
    """A huge dt must fail before the clock or a position changes."""

    def test_cli_rejects_a_step_that_does_not_shrink(self) -> None:
        def invoke() -> None:
            with patch("sys.stderr", new_callable=StringIO) as stderr:
                with self.assertRaises(SystemExit) as caught:
                    main(["--steps", "1", "--dt", "1e17"])
            self.assertNotEqual(caught.exception.code, 0)
            self.assertIn("dt", stderr.getvalue().lower())
            self.assertNotIn("Traceback", stderr.getvalue())

        _bounded(invoke)

    def test_step_rejects_without_moving(self) -> None:
        drone = DroneState("solo", Vec3(1.0, 2.0, 3.0))
        sim = SwarmSimulation({"solo": drone}, {})
        clock = sim.sim_time
        place = drone.position

        def invoke() -> None:
            with self.assertRaises(ValueError):
                sim.step(dt=1e17)

        _bounded(invoke)
        self.assertEqual(sim.sim_time, clock)
        self.assertEqual(drone.position, place)

    def test_two_second_step_finishes(self) -> None:
        drone = DroneState("solo", Vec3(0.0, 0.0, 0.0))
        sim = SwarmSimulation({"solo": drone}, {})
        sim.step(dt=2.0)
        self.assertEqual(sim.sim_time, 2.0)
