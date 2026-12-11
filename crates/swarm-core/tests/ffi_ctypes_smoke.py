"""Smoke test loading the compiled swarm-core cdylib via Python ctypes."""
import ctypes, os, pathlib, sys


class FfiVec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class FfiAgentState(ctypes.Structure):
    _fields_ = [
        ("pos", FfiVec3), ("vel", FfiVec3), ("pref_vel", FfiVec3),
        ("radius", ctypes.c_double), ("max_speed", ctypes.c_double),
    ]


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


def main() -> None:
    lib = ctypes.CDLL(str(library_path()))
    lib.swarm_sim_new.restype, lib.swarm_sim_new.argtypes = ctypes.c_void_p, [ctypes.c_double, ctypes.c_double]
    lib.swarm_sim_free.argtypes = [ctypes.c_void_p]
    lib.swarm_sim_add_agent.restype, lib.swarm_sim_add_agent.argtypes = ctypes.c_bool, [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(FfiAgentState)]
    lib.swarm_sim_add_task.restype, lib.swarm_sim_add_task.argtypes = ctypes.c_bool, [ctypes.c_void_p, ctypes.c_uint32, FfiVec3]
    lib.swarm_sim_step.restype, lib.swarm_sim_step.argtypes = FfiSimMetrics, [ctypes.c_void_p]
    lib.swarm_sim_agent_positions.restype, lib.swarm_sim_agent_positions.argtypes = ctypes.c_size_t, [ctypes.c_void_p, ctypes.POINTER(FfiVec3), ctypes.c_size_t]

    sim = lib.swarm_sim_new(0.1, 1.5)
    assert sim
    try:
        agent = FfiAgentState(FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), FfiVec3(0, 0, 0), 0.5, 2.0)
        assert lib.swarm_sim_add_agent(sim, 1, ctypes.byref(agent))
        assert lib.swarm_sim_add_task(sim, 10, FfiVec3(10.0, 0.0, 0.0))
        for step in (1, 2, 3):
            m = lib.swarm_sim_step(sim)
            assert m.step_index == step and m.assignments == 1
        out = (FfiVec3 * 2)()
        assert lib.swarm_sim_agent_positions(sim, out, 2) == 1 and out[0].x > 0.0
    finally:
        lib.swarm_sim_free(sim)


if __name__ == "__main__":
    main()
