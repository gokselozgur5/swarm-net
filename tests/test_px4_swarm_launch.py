"""Regression tests for sim/launch/px4_swarm_jazzy.launch.py."""

import importlib.util
import sys
import types
from pathlib import Path
from unittest import mock

LAUNCH_PATH = Path(__file__).resolve().parents[1] / "sim" / "launch" / "px4_swarm_jazzy.launch.py"


def _load_launch_module():
    launch_mod = types.ModuleType("launch")
    actions_mod = types.ModuleType("launch.actions")
    subs_mod = types.ModuleType("launch.substitutions")
    launch_mod.LaunchDescription = lambda entities: types.SimpleNamespace(entities=entities)
    actions_mod.DeclareLaunchArgument = lambda name, default_value="": types.SimpleNamespace(
        name=name, default_value=default_value
    )
    actions_mod.ExecuteProcess = lambda **kw: types.SimpleNamespace(**kw)
    actions_mod.OpaqueFunction = lambda function: types.SimpleNamespace(function=function)
    subs_mod.LaunchConfiguration = lambda name: types.SimpleNamespace(
        perform=lambda ctx: ctx[name]
    )
    stubs = {"launch": launch_mod, "launch.actions": actions_mod, "launch.substitutions": subs_mod}
    spec = importlib.util.spec_from_file_location("px4_swarm_jazzy_launch", LAUNCH_PATH)
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module, stubs


def test_px4_instances_follow_dds_port():
    module, stubs = _load_launch_module()
    with mock.patch.dict(sys.modules, stubs):
        desc = module.generate_launch_description()
        opaque = next(e for e in desc.entities if hasattr(e, "function"))
        ctx = {e.name: e.default_value for e in desc.entities if hasattr(e, "default_value")}
        ctx["dds_port"] = "9999"
        ctx["num_drones"] = "2"
        actions = opaque.function(ctx)

    agent = next(a for a in actions if a.cmd[0] == "MicroXRCEAgent")
    assert agent.cmd[agent.cmd.index("-p") + 1] == "9999"
    px4_procs = [a for a in actions if a.cmd[0] == "px4"]
    assert len(px4_procs) == 2
    for proc in px4_procs:
        assert proc.additional_env.get("PX4_UXRCE_DDS_PORT") == "9999"
