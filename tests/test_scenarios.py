"""Unit tests for prebuilt swarm scenario runners."""

import unittest
from unittest.mock import patch

from swarm_net.scenarios import (
    ScenarioResult,
    run_area_search,
    run_dynamic_formation,
    run_jamming_failover,
)
from swarm_net.sim import SwarmSimulation


class ScenarioRunnerTests(unittest.TestCase):
    def test_area_search_completes_all_grid_tasks(self) -> None:
        result = run_area_search(drone_count=3, grid_size=2, max_steps=40)
        self.assertIsInstance(result, ScenarioResult)
        self.assertEqual(result.name, "area_search")
        self.assertEqual(result.completed_tasks, 4)
        self.assertEqual(result.total_tasks, 4)
        self.assertEqual(result.alive_drones, 3)

    def test_jamming_failover_recovers_with_remaining_drones(self) -> None:
        result = run_jamming_failover(max_steps=80)
        self.assertEqual(result.name, "jamming_failover")
        self.assertEqual(result.alive_drones, 2)
        self.assertEqual(result.completed_tasks, result.total_tasks)

    def test_dynamic_formation_reaches_all_slots(self) -> None:
        result = run_dynamic_formation(drone_count=4, radius=40.0, max_steps=40)
        self.assertEqual(result.name, "dynamic_formation")
        self.assertEqual(result.completed_tasks, 4)
        self.assertEqual(result.total_tasks, 4)
        self.assertEqual(result.alive_drones, 4)

    def test_dynamic_formation_uses_distinct_slots_for_more_than_four_drones(
        self,
    ) -> None:
        captured: list[SwarmSimulation] = []

        def _capture_sim(*args, **kwargs) -> SwarmSimulation:
            sim = SwarmSimulation(*args, **kwargs)
            captured.append(sim)
            return sim

        with patch("swarm_net.scenarios.SwarmSimulation", side_effect=_capture_sim):
            result = run_dynamic_formation(drone_count=8, radius=50.0, max_steps=60)

        self.assertEqual(result.completed_tasks, 8)
        self.assertEqual(result.total_tasks, 8)
        self.assertEqual(len(captured), 1)
        sim = captured[0]
        final_positions = {
            (round(d.position.x, 3), round(d.position.y, 3), round(d.position.z, 3))
            for d in sim.drones.values()
        }
        self.assertEqual(len(final_positions), 8)

    def test_jamming_failover_zero_max_steps_executes_no_steps(self) -> None:
        result = run_jamming_failover(max_steps=0)
        self.assertEqual(result.steps, 0)
        self.assertEqual(result.alive_drones, 3)
        self.assertEqual(result.completed_tasks, 0)


if __name__ == "__main__":
    unittest.main()
