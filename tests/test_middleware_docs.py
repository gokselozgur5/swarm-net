from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("filename", ["README.md", "docs/ARCHITECTURE.md"])
def test_middleware_status_points_to_transport_roadmap(filename):
    document = ROOT / filename
    for line in document.read_text().splitlines():
        if "planned" in line.lower() and "ROADMAP.md#2-" in line:
            target = line.split("](")[1].split("#")[0]
            assert (document.parent / target).resolve() == ROOT / "docs/ROADMAP.md"
            return
    pytest.fail("Missing planned middleware status and roadmap link")
