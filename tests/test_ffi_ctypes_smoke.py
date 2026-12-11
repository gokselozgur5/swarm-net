"""The ctypes smoke test loads the debug library from CARGO_TARGET_DIR."""

import importlib.util
import sys
from pathlib import Path

_SMOKE = (
    Path(__file__).resolve().parents[1] / "crates/swarm-core/tests/ffi_ctypes_smoke.py"
).resolve()


def _smoke():
    spec = importlib.util.spec_from_file_location("ffi_ctypes_smoke", _SMOKE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _library_name() -> str:
    return {"darwin": "libswarm_core.dylib", "win32": "swarm_core.dll"}.get(
        sys.platform, "libswarm_core.so"
    )


def test_cargo_target_dir_selects_debug_library(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("CARGO_TARGET_DIR", str(tmp_path))
    assert _smoke().library_path() == tmp_path / "debug" / _library_name()


def test_unset_cargo_target_dir_uses_crate_debug(monkeypatch) -> None:
    monkeypatch.delenv("CARGO_TARGET_DIR", raising=False)
    expected = _SMOKE.parents[1] / "target" / "debug" / _library_name()
    assert _smoke().library_path() == expected
