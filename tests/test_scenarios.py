"""Unit tests for prebuilt swarm scenario runners."""

import unittest

from swarm_net.scenarios import (
    ScenarioResult,
    run_area_search,
    run_dynamic_formation,
    run_jamming_failover,
)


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


if __name__ == "__main__":
    unittest.main()
