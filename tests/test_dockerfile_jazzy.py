from pathlib import Path
import re


DOCKERFILE_PATH = Path(__file__).resolve().parents[1] / "docker" / "Dockerfile.jazzy"
SHA40_RE = r"[0-9a-f]{40}"


def _dockerfile_text() -> str:
    return DOCKERFILE_PATH.read_text(encoding="utf-8")


def test_dockerfile_pins_fastcdr_and_fastdds_commits() -> None:
    text = _dockerfile_text()
    for arg_name in ("FASTCDR_COMMIT", "FASTDDS_COMMIT", "UXRCE_COMMIT"):
        pattern = rf"^ARG\s+{arg_name}={SHA40_RE}\s*$"
        assert re.search(pattern, text, re.MULTILINE), (
            f"Dockerfile.jazzy must pin {arg_name} to a 40-char commit SHA"
        )


def test_dockerfile_builds_pinned_fastcdr_and_fastdds_before_uxrce() -> None:
    text = _dockerfile_text()
    assert "https://github.com/eProsima/Fast-CDR.git" in text
    assert "https://github.com/eProsima/Fast-DDS.git" in text
    assert "-DUAGENT_USE_SYSTEM_FASTCDR=ON" in text
    assert "-DUAGENT_USE_SYSTEM_FASTDDS=ON" in text


def test_dockerfile_header_documents_pinned_middleware_commits() -> None:
    header = "\n".join(_dockerfile_text().splitlines()[:6])
    assert "FASTCDR_COMMIT" in header
    assert "FASTDDS_COMMIT" in header
    assert "UXRCE_COMMIT" in header
