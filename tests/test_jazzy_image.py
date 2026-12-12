"""File checks for the Jazzy image user and build context."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_dockerfile_user_is_not_root() -> None:
    text = (ROOT / "docker" / "Dockerfile.jazzy").read_text(encoding="utf-8")
    users = [
        line.split()[1]
        for line in text.splitlines()
        if line.startswith("USER ")
    ]
    assert users
    assert all(user not in {"root", "0"} for user in users)
    assert "crates/swarm-core" in text


def test_dockerignore_lists_heavy_trees() -> None:
    text = (ROOT / ".dockerignore").read_text(encoding="utf-8")
    for name in ("crates/", "tests/", "assets/", "foxglove/"):
        assert name in text
