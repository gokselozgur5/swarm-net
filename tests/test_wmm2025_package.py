"""A copied package must import declination without the Rust coefficient tree."""

import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from contextlib import chdir
from pathlib import Path

from setuptools.build_meta import build_wheel


def test_copied_package_imports_declination_without_rust_tree() -> None:
    """Import magnetic_declination from a swarm_net copy that has no crates tree."""
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        package_root = tmp_path / "package"
        outside = tmp_path / "outside"
        package_root.mkdir()
        outside.mkdir()
        shutil.copytree(root / "swarm_net", package_root / "swarm_net")
        assert not (package_root / "crates").exists()
        env = os.environ.copy()
        env["PYTHONPATH"] = str(package_root)
        # python -I ignores PYTHONPATH, so the copy is selected with PYTHONPATH.
        proc = subprocess.run(
            [sys.executable, "-c", "import swarm_net.magnetic_declination"],
            cwd=outside,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
    assert proc.returncode == 0, proc.stderr


def test_wheel_archive_contains_wmm_coefficient_table(tmp_path: Path) -> None:
    """The built wheel must contain swarm_net/wmm2025.cof."""
    root = Path(__file__).resolve().parents[1]
    with chdir(root):
        wheel_name = build_wheel(str(tmp_path))
    with zipfile.ZipFile(tmp_path / wheel_name) as archive:
        assert "swarm_net/wmm2025.cof" in archive.namelist()
