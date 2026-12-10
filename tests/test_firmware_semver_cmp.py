"""Unit tests for swarm_net.firmware_semver_cmp."""

import pytest

from swarm_net.firmware_semver_cmp import (
    SemVer,
    SemVerError,
    UpgradeCompatibility,
    UpgradePolicy,
    check_ota_upgrade,
    compare_semver,
    parse_semver,
)


@pytest.mark.parametrize("bad", ["", "1.2", "1.2.3.4", "01.2.3", "1.-2.3", "1.2.a"])
def test_parse_semver_rejects_malformed(bad: str) -> None:
    with pytest.raises(SemVerError):
        parse_semver(bad)


def test_parse_semver_valid_and_compare() -> None:
    assert parse_semver("1.2.3") == SemVer(1, 2, 3)
    assert parse_semver("0.0.0") == SemVer(0, 0, 0)
    assert compare_semver("1.2.3", "1.2.4") == -1
    assert compare_semver("2.0.0", "1.9.9") == 1
    assert compare_semver("1.2.3", "1.2.3") == 0


def test_check_ota_upgrade_policies() -> None:
    strict = UpgradePolicy()
    assert check_ota_upgrade("1.2.3", "1.2.3", strict) == UpgradeCompatibility.ALREADY_INSTALLED
    assert check_ota_upgrade("1.2.3", "1.3.0", strict) == UpgradeCompatibility.COMPATIBLE
    assert check_ota_upgrade("1.2.3", "1.2.0", strict) == UpgradeCompatibility.DOWNGRADE_BLOCKED
    assert check_ota_upgrade("1.2.3", "2.0.0", strict) == UpgradeCompatibility.MAJOR_JUMP_BLOCKED

    permissive = UpgradePolicy(allow_downgrade=True, allow_major_jump=True)
    assert check_ota_upgrade("1.2.3", "1.2.0", permissive) == UpgradeCompatibility.COMPATIBLE
    assert check_ota_upgrade("1.2.3", "2.0.0", permissive) == UpgradeCompatibility.COMPATIBLE
