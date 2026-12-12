"""Tests for package entrypoint and pyproject metadata."""

import subprocess
import sys
import tomllib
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


def test_declared_dependencies_match_shipped_imports() -> None:
    """NumPy is a base requirement; the viewer stays an extra."""
    root = Path(__file__).resolve().parent.parent
    text = (root / "pyproject.toml").read_text(encoding="utf-8")
    project = tomllib.loads(text)["project"]
    base = [item.split(">=")[0].split("==")[0].strip().lower() for item in project["dependencies"]]
    viewer = [
        item.split(">=")[0].split("==")[0].strip().lower()
        for item in project["optional-dependencies"]["viewer"]
    ]
    assert "numpy" in base
    assert "foxglove-websocket" not in base
    assert viewer == ["foxglove-websocket"]


def test_test_extra_declares_setuptools_for_the_wheel_check() -> None:
    """Collection imports setuptools, so the README test extra must install it."""
    root = Path(__file__).resolve().parent.parent
    project = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    test_extra = project["optional-dependencies"]["test"]
    assert "setuptools>=77" in test_extra
