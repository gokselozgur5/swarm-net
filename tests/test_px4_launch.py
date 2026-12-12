"""Launch-file checks. These tests do not start Gazebo."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_physics_label_matches_four_millisecond_step() -> None:
    text = (ROOT / "sim" / "worlds" / "swarm_arena.sdf").read_text(encoding="utf-8")
    assert '<physics name="4ms"' in text
    assert "<max_step_size>0.004</max_step_size>" in text


def test_px4_starts_after_named_gazebo() -> None:
    text = (ROOT / "sim" / "launch" / "px4_swarm_jazzy.launch.py").read_text(encoding="utf-8")
    assert "PX4_GZ_STANDALONE" in text
    assert "PX4_GZ_WORLD" in text
    assert "RegisterEventHandler" not in text
    spawn = text.split("def _spawn_px4_swarm", 1)[1]
    assert spawn.index("world_name") < spawn.index("_px4_process")
