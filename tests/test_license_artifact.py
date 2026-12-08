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


def test_jazzy_copies_declared_license_before_editable_install() -> None:
    dockerfile = (ROOT / "docker/Dockerfile.jazzy").read_text()
    stage = dockerfile.split("WORKDIR /opt/swarm-net", 1)[1].split("RUN pip3 install", 1)[0]
    root_inputs = {
        source
        for line in stage.splitlines()
        if line.startswith("COPY ") and line.split()[-1] in (".", "./")
        for source in line.split()[1:-1]
    }
    assert "LICENSE" in root_inputs
