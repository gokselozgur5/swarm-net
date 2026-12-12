"""Task allocation walks the task map a bounded number of times."""

from swarm_net.coordinator import SwarmCoordinator
from swarm_net.models import DroneState, Task, Vec3


class CountingMap(dict):
    """Count each full items() or values() walk."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.full_passes = 0

    def items(self):
        self.full_passes += 1
        return super().items()

    def values(self):
        self.full_passes += 1
        return super().values()


def _tasks(count):
    body = {}
    for index in range(count):
        task_id = f"t{index:04d}"
        body[task_id] = Task(task_id, Vec3(float(index), 0.0, 0.0), priority=index % 7)
    return CountingMap(body)


def _bidder(name, x):
    return DroneState(name, Vec3(x, 0.0, 0.0), battery=90.0)


def test_map_passes_stay_bounded_for_an_empty_fleet():
    coord = SwarmCoordinator()
    small = _tasks(32)
    large = _tasks(256)
    assert coord.allocate_tasks({}, small) == 0
    assert coord.allocate_tasks({}, large) == 0
    assert small.full_passes == large.full_passes
    assert small.full_passes <= 2


def test_map_passes_stay_bounded_with_bidders():
    coord = SwarmCoordinator()
    small = _tasks(32)
    large = _tasks(256)
    assert coord.allocate_tasks({"a": _bidder("a", 0.0)}, small) == 1
    assert coord.allocate_tasks({"a": _bidder("a", 0.0)}, large) == 1
    assert small.full_passes == large.full_passes
    assert small.full_passes <= 2


def test_priority_task_id_and_first_usable_key():
    tasks = {
        "low": Task("a", Vec3(0.0, 0.0, 0.0), priority=2),
        "high-z": Task("z", Vec3(0.0, 0.0, 0.0), priority=4),
        "high-a": Task("a", Vec3(5.0, 0.0, 0.0), priority=4),
    }
    first = _bidder("only", 0.0)
    assert SwarmCoordinator().allocate_tasks({"only": first}, tasks) == 1
    assert tasks["high-a"].assigned_to == "only"
    assert first.active_task_id == "high-a"
    shared = Task("late", Vec3(0.0, 0.0, 0.0), priority=9)
    dup = {False: shared, "keep": shared, "later": shared}
    second = _bidder("only", 1.0)
    assert SwarmCoordinator().allocate_tasks({"only": second}, dup) == 1
    assert second.active_task_id == "keep"
