"""Inspect launch arguments without opening network sockets or starting processes."""

import runpy
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.mark.parametrize("overrides,endpoint", [
    ({}, "tcp/127.0.0.1:7447"),
    ({"zenoh_host": "127.0.0.2", "zenoh_port": "7448"}, "tcp/127.0.0.2:7448"),
])
def test_bridge_listener_from_launch_context(monkeypatch, overrides, endpoint):
    config = lambda key: SimpleNamespace(perform=lambda context: context[key])
    actions = SimpleNamespace(
        DeclareLaunchArgument=lambda name, default_value: (name, default_value),
        ExecuteProcess=lambda cmd, **kwargs: cmd,
        OpaqueFunction=lambda function: function,
    )
    monkeypatch.setitem(sys.modules, "launch", SimpleNamespace(LaunchDescription=list))
    monkeypatch.setitem(sys.modules, "launch.actions", actions)
    monkeypatch.setitem(sys.modules, "launch.substitutions", SimpleNamespace(LaunchConfiguration=config))
    script = Path(__file__).resolve().parents[1] / "sim/launch/px4_swarm_jazzy.launch.py"
    description = runpy.run_path(str(script))["generate_launch_description"]()
    context = dict(item for item in description if isinstance(item, tuple))
    context.update(num_drones="0", **overrides)
    build, = (item for item in description if callable(item))
    bridge, = (cmd for cmd in build(context) if cmd[0] == "zenoh-bridge-ros2dds")
    assert bridge == ["zenoh-bridge-ros2dds", "-l", endpoint]
