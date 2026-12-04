"""Tests for package entrypoint and pyproject metadata."""

import subprocess
import sys
from pathlib import Path


def test_python_m_swarm_net_help() -> None:
    """Verify `python3 -m swarm_net --help` exits cleanly."""
    proc = subprocess.run(
        [sys.executable, "-m", "swarm_net", "--help"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0
    assert "usage:" in proc.stdout.lower()


def test_pyproject_toml_exists() -> None:
    """Verify minimal pyproject.toml defines swarm-net package."""
    root = Path(__file__).resolve().parent.parent
    pyproject = (root / "pyproject.toml").read_text(encoding="utf-8")
    assert 'name = "swarm-net"' in pyproject
    assert 'swarm_net.cli:main' in pyproject
