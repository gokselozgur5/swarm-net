"""Reclaim, movement, and replay share one task-map key."""

from pathlib import Path

from swarm_net.models import DroneState, Task, Vec3
from swarm_net.replay import FlightRecorder, FlightReplayer
from swarm_net.sim import SwarmSimulation


def _pair(key):
    drones = {
        "A": DroneState("A", Vec3(0.0, 0.0, 10.0)),
        "B": DroneState("B", Vec3(0.0, 60.0, 10.0)),
    }
    task = Task("go", Vec3(50.0, 0.0, 10.0))
    sim = SwarmSimulation(drones, {key: task}, speed_mps=5.0)
    return sim, drones, task


def test_reclaim_follows_the_map_key() -> None:
    for key in ("go", "alias"):
        sim, drones, task = _pair(key)
        sim.step(dt=1.0)
        assert task.assigned_to == "A"
        drones["A"].last_heartbeat = -100
        drones["A"].battery = 5
        sim.step(dt=1.0)
        assert task.assigned_to == "B"
        assert drones["B"].active_task_id == key
        assert drones["A"].active_task_id != key


def test_jammed_integer_key_has_one_owner(tmp_path: Path) -> None:
    sim, drones, task = _pair(0)
    sim.step(dt=1.0)
    sim.mesh.jam("A")
    for _ in range(4):
        sim.step(dt=1.0)
    holders = [drone.drone_id for drone in drones.values() if drone.active_task_id == 0]
    assert holders == ["B"]
    assert task.assigned_to == "B"
    drones["A"].active_task_id = 1
    log_path = tmp_path / "flight.jsonl"
    with FlightRecorder(log_path) as recorder:
        recorder.record(0, drones)
    replayed = FlightReplayer(log_path).load()[0].drones
    assert replayed["A"].active_task_id == 1
    assert replayed["B"].active_task_id == 0
