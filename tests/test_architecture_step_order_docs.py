"""Regression tests for simulation step order in docs/ARCHITECTURE.md."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARCH_DOC = ROOT / "docs" / "ARCHITECTURE.md"


def _step_data_flow_section() -> str:
    text = ARCH_DOC.read_text(encoding="utf-8")
    _, section = text.split("## Simulation Step Data Flow", maxsplit=1)
    return section.split("## ", maxsplit=1)[0]


def test_reclaim_is_documented_before_heartbeat_refresh() -> None:
    section = _step_data_flow_section()
    reclaim_idx = section.index("reclaim_stale_tasks")
    refresh_idx = section.index("Heartbeat refresh")
    assert reclaim_idx < refresh_idx


def test_heard_condition_and_pending_delivery_refresh_are_documented() -> None:
    section = _step_data_flow_section()
    assert "_deliver_pending_mission" in section
    assert "stamps `last_heartbeat = sim_time`" in section
    assert "alive, unjammed drones that were heard" in section
    assert "bool(drone.neighbors) or drone.active_task_id is not None" in section
