"""Smoke test loading the compiled swarm-core cdylib via Python ctypes."""
import ctypes, os, pathlib, sys


class FfiVec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class FfiAgentState(ctypes.Structure):
    _fields_ = [
        ("pos", FfiVec3), ("vel", FfiVec3), ("pref_vel", FfiVec3),
        ("radius", ctypes.c_double), ("max_speed", ctypes.c_double),
    ]


class FfiBid(ctypes.Structure):
    _fields_ = [("agent_id", ctypes.c_uint32), ("task_id", ctypes.c_uint32), ("score", ctypes.c_double)]


class FfiTaskAssignment(ctypes.Structure):
    _fields_ = [("agent_id", ctypes.c_uint32), ("task_id", ctypes.c_uint32)]


class FfiSimMetrics(ctypes.Structure):
    _fields_ = [
        ("step_index", ctypes.c_size_t), ("assignments", ctypes.c_size_t),
        ("dropped_packets", ctypes.c_size_t),
    ]


def library_path() -> pathlib.Path:
    selected = os.environ.get("CARGO_TARGET_DIR")
    if selected:
        root = pathlib.Path(selected) / "debug"
    else:
        root = pathlib.Path(__file__).resolve().parents[1] / "target" / "debug"
    name = {"darwin": "libswarm_core.dylib", "win32": "swarm_core.dll"}.get(
        sys.platform, "libswarm_core.so"
    )
    return root / name


def six_x(lib, target_x: float) -> list[float]:
    sim = lib.swarm_sim_new(0.1, 1.5)
    assert sim
    try:
        agent = FfiAgentState(FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
        assert lib.swarm_sim_add_agent(sim, 1, ctypes.byref(agent))
        assert lib.swarm_sim_add_task(sim, 10, FfiVec3(target_x, 0.0, 0.0))
        xs: list[float] = []
        out = (FfiVec3 * 1)()
        for _ in range(6):
            lib.swarm_sim_step(sim)
            assert lib.swarm_sim_agent_positions(sim, out, 1) == 1
            xs.append(out[0].x)
        return xs
    finally:
        lib.swarm_sim_free(sim)


def duplicate_ids(lib) -> tuple[float, float]:
    agent = FfiAgentState(FfiVec3(-10, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
    again = FfiAgentState(FfiVec3(10, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
    sim = lib.swarm_sim_new(0.1, 1.5)
    assert sim
    try:
        assert lib.swarm_sim_add_agent(sim, 1, ctypes.byref(agent))
        assert not lib.swarm_sim_add_agent(sim, 1, ctypes.byref(again))
        assert lib.swarm_sim_add_task(sim, 7, FfiVec3(0.0, 0.0, 0.0))
        lib.swarm_sim_step(sim)
        out = (FfiVec3 * 2)()
        assert lib.swarm_sim_agent_positions(sim, out, 2) == 1
        dup_agent = out[0].x
    finally:
        lib.swarm_sim_free(sim)
    sim = lib.swarm_sim_new(0.1, 1.5)
    assert sim
    try:
        home = FfiAgentState(FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
        assert lib.swarm_sim_add_agent(sim, 1, ctypes.byref(home))
        assert lib.swarm_sim_add_task(sim, 10, FfiVec3(-20.0, 0.0, 0.0))
        assert not lib.swarm_sim_add_task(sim, 10, FfiVec3(1.0, 0.0, 0.0))
        lib.swarm_sim_step(sim)
        out = (FfiVec3 * 1)()
        assert lib.swarm_sim_agent_positions(sim, out, 1) == 1
        dup_task = out[0].x
    finally:
        lib.swarm_sim_free(sim)
    return dup_agent, dup_task


def main() -> None:
    lib = ctypes.CDLL(str(library_path()))
    lib.swarm_sim_new.restype, lib.swarm_sim_new.argtypes = ctypes.c_void_p, [ctypes.c_double, ctypes.c_double]
    lib.swarm_sim_free.argtypes = [ctypes.c_void_p]
    lib.swarm_sim_add_agent.restype, lib.swarm_sim_add_agent.argtypes = ctypes.c_bool, [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(FfiAgentState)]
    lib.swarm_sim_add_task.restype, lib.swarm_sim_add_task.argtypes = ctypes.c_bool, [ctypes.c_void_p, ctypes.c_uint32, FfiVec3]
    lib.swarm_sim_step.restype, lib.swarm_sim_step.argtypes = FfiSimMetrics, [ctypes.c_void_p]
    lib.swarm_sim_agent_positions.restype, lib.swarm_sim_agent_positions.argtypes = ctypes.c_size_t, [ctypes.c_void_p, ctypes.POINTER(FfiVec3), ctypes.c_size_t]
    lib.swarm_assign_tasks.restype = ctypes.c_size_t
    lib.swarm_assign_tasks.argtypes = [ctypes.POINTER(FfiBid), ctypes.c_size_t, ctypes.POINTER(FfiTaskAssignment), ctypes.c_size_t]
    lib.swarm_orca_step.restype = FfiVec3
    lib.swarm_orca_step.argtypes = [ctypes.POINTER(FfiAgentState), ctypes.POINTER(FfiAgentState), ctypes.c_size_t, ctypes.c_double]

    assert not lib.swarm_sim_new(float("inf"), 1.5)
    bids = (FfiBid * 2)(FfiBid(1, 10, 5.0), FfiBid(2, 20, float("nan")))
    assigned = (FfiTaskAssignment * 2)()
    assert lib.swarm_assign_tasks(bids, 2, assigned, 2) == 0
    straight = FfiAgentState(FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), FfiVec3(1, 0, 0), 0.5, 2.0)
    stopped = lib.swarm_orca_step(ctypes.byref(straight), None, 0, float("inf"))
    assert (stopped.x, stopped.y, stopped.z) == (0.0, 0.0, 0.0)

    sim = lib.swarm_sim_new(0.1, 1.5)
    assert sim
    try:
        agent = FfiAgentState(FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
        assert lib.swarm_sim_add_agent(sim, 1, ctypes.byref(agent))
        assert lib.swarm_sim_add_task(sim, 10, FfiVec3(10.0, 0.0, 0.0))
        nan_agent = FfiAgentState(FfiVec3(float("nan"), 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
        assert not lib.swarm_sim_add_agent(sim, 2, ctypes.byref(nan_agent))
        assert not lib.swarm_sim_add_task(sim, 11, FfiVec3(float("inf"), 0.0, 0.0))
        finite = (FfiBid * 1)(FfiBid(1, 10, 4.0))
        one = (FfiTaskAssignment * 1)()
        assert lib.swarm_assign_tasks(finite, 1, one, 1) == 1 and one[0].task_id == 10
        stepped = lib.swarm_orca_step(ctypes.byref(agent), None, 0, 1.5)
        assert stepped.x == 0.0 and stepped.y == 0.0
        for step in (1, 2, 3):
            m = lib.swarm_sim_step(sim)
            assert m.step_index == step and m.assignments == 1
        out = (FfiVec3 * 2)()
        assert lib.swarm_sim_agent_positions(sim, out, 2) == 1 and out[0].x > 0.0
    finally:
        lib.swarm_sim_free(sim)
    for target_x in (0.3, 0.4):
        xs = six_x(lib, target_x)
        assert all(abs(x - target_x) <= 1e-6 for x in xs[1:]), xs
    dup_agent, dup_task = duplicate_ids(lib)
    assert abs(dup_agent + 9.8) <= 1e-9 and abs(dup_task + 0.2) <= 1e-9, (dup_agent, dup_task)


if __name__ == "__main__":
    main()
