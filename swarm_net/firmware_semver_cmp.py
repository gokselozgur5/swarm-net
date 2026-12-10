"""SemVer 2.0.0 major.minor.patch parser, comparator, and OTA checker."""

from dataclasses import dataclass
from enum import Enum


class SemVerError(ValueError):
    """Raised when a SemVer string is malformed."""


@dataclass(frozen=True, order=True)
class SemVer:
    """Semantic version triple for UAV flight-controller firmware."""

    major: int
    minor: int
    patch: int


@dataclass(frozen=True)
class UpgradePolicy:
    """Policy governing OTA firmware upgrades."""

    allow_downgrade: bool = False
    allow_major_jump: bool = False


class UpgradeCompatibility(str, Enum):
    """Result of checking an OTA upgrade."""

    COMPATIBLE = "compatible"
    ALREADY_INSTALLED = "already_installed"
    DOWNGRADE_BLOCKED = "downgrade_blocked"
    MAJOR_JUMP_BLOCKED = "major_jump_blocked"


def parse_component(part: str) -> int:
    """Parse a single numeric SemVer component, rejecting leading zeros."""
    if not part or (len(part) > 1 and part.startswith("0")) or not part.isdigit():
        raise SemVerError(f"invalid semver component: {part!r}")
    return int(part)


def parse_semver(version: str) -> SemVer:
    """Parse a strict major.minor.patch SemVer 2.0.0 string."""
    parts = version.strip().split(".")
    if len(parts) != 3:
        raise SemVerError(f"invalid semver format: {version!r}")
    return SemVer(parse_component(parts[0]), parse_component(parts[1]), parse_component(parts[2]))


def compare_semver(a: str, b: str) -> int:
    """Total-order comparator returning -1, 0, or 1."""
    va, vb = parse_semver(a), parse_semver(b)
    return -1 if va < vb else (1 if va > vb else 0)


def check_ota_upgrade(
    current: str, target: str, policy: UpgradePolicy = UpgradePolicy()
) -> UpgradeCompatibility:
    """Evaluate whether an OTA upgrade from current to target is compatible."""
    cur, tgt = parse_semver(current), parse_semver(target)
    if cur == tgt:
        return UpgradeCompatibility.ALREADY_INSTALLED
    if tgt < cur and not policy.allow_downgrade:
        return UpgradeCompatibility.DOWNGRADE_BLOCKED
    if tgt.major > cur.major and not policy.allow_major_jump:
        return UpgradeCompatibility.MAJOR_JUMP_BLOCKED
    return UpgradeCompatibility.COMPATIBLE
