"""Source checks for the Foxglove swarm control panel stub."""

from pathlib import Path

PANEL = (
    Path(__file__).resolve().parents[1]
    / "foxglove"
    / "extension"
    / "src"
    / "SwarmControlPanel.ts"
)


def test_panel_element_survives_first_render() -> None:
    text = PANEL.read_text(encoding="utf-8")
    assert "data-panel" in text
    assert "SwarmNodeState" not in text
    assert "root.textContent" not in text
