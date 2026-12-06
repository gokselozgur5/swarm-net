"""The declared MIT terms must ship as text with both packages."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COPYRIGHT = "Copyright (c) 2026 Göksel Özgür"
GRANT = "Permission is hereby granted, free of charge"


def test_license_text_is_the_declared_mit_notice() -> None:
    text = (ROOT / "LICENSE").read_text(encoding="utf-8")
    assert COPYRIGHT in text
    assert GRANT in text
    assert "THE SOFTWARE IS PROVIDED \"AS IS\"" in text


def test_rust_crate_points_at_the_same_license_file() -> None:
    cargo = (ROOT / "crates/swarm-core/Cargo.toml").read_text(encoding="utf-8")
    assert 'license = "MIT"' in cargo
    assert 'license-file = "../../LICENSE"' in cargo


def test_python_metadata_names_mit_and_packs_the_same_file() -> None:
    project = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert 'license = "MIT"' in project
    assert 'license-files = ["LICENSE"]' in project
