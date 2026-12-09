from pathlib import Path
import re


COMPOSE_PATH = Path(__file__).resolve().parents[1] / "docker" / "compose.jazzy.yml"


def _swarm_net_jazzy_environment_lines() -> list[str]:
    lines = COMPOSE_PATH.read_text(encoding="utf-8").splitlines()
    in_service = False
    in_env = False
    env_lines: list[str] = []
    for line in lines:
        if re.match(r"^  swarm-net-jazzy:\s*$", line):
            in_service = True
            continue
        if in_service and re.match(r"^  \S", line):
            break
        if in_service and re.match(r"^    environment:\s*$", line):
            in_env = True
            continue
        if in_env:
            if re.match(r"^    \S", line):
                break
            stripped = line.strip()
            if stripped.startswith("- "):
                value = stripped[2:].strip()
                if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
                    value = value[1:-1]
                env_lines.append(value)
    return env_lines


def test_swarm_net_jazzy_targets_compose_zenoh_router() -> None:
    env_lines = _swarm_net_jazzy_environment_lines()
    overrides = [
        line.split("=", 1)[1]
        for line in env_lines
        if line.startswith("ZENOH_CONFIG_OVERRIDE=")
    ]
    assert len(overrides) == 1, "swarm-net-jazzy must set ZENOH_CONFIG_OVERRIDE"
    override = overrides[0]
    assert 'mode="client"' in override
    assert 'connect/endpoints=["tcp/zenoh-router:7447"]' in override
