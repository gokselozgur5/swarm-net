//! SemVer 2.0.0 major.minor.patch parser and OTA compatibility checker.

/// Errors returned when parsing a SemVer 2.0.0 version string.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemVerError {
    Empty,
    InvalidFormat,
    LeadingZero,
    InvalidNumber,
}

/// Semantic version triple for UAV flight-controller firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SemVer {
    pub major: u32,
    pub minor: u32,
    pub patch: u32,
}

/// Policy governing OTA firmware upgrades.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UpgradePolicy {
    pub allow_downgrade: bool,
    pub allow_major_jump: bool,
}

/// Result of checking an OTA upgrade from current to target firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UpgradeCompatibility {
    Compatible,
    AlreadyInstalled,
    DowngradeBlocked,
    MajorJumpBlocked,
}

/// Parse a single numeric SemVer component, rejecting leading zeros.
pub fn parse_component(part: &str) -> Result<u32, SemVerError> {
    if part.is_empty() {
        return Err(SemVerError::Empty);
    }
    if part.len() > 1 && part.starts_with('0') {
        return Err(SemVerError::LeadingZero);
    }
    if !part.bytes().all(|b| b.is_ascii_digit()) {
        return Err(SemVerError::InvalidNumber);
    }
    part.parse::<u32>().map_err(|_| SemVerError::InvalidNumber)
}

/// Parse a strict `major.minor.patch` SemVer 2.0.0 string.
pub fn parse_semver(input: &str) -> Result<SemVer, SemVerError> {
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return Err(SemVerError::Empty);
    }
    let mut parts = trimmed.split('.');
    let major = parts.next().ok_or(SemVerError::InvalidFormat)?;
    let minor = parts.next().ok_or(SemVerError::InvalidFormat)?;
    let patch = parts.next().ok_or(SemVerError::InvalidFormat)?;
    if parts.next().is_some() {
        return Err(SemVerError::InvalidFormat);
    }
    Ok(SemVer {
        major: parse_component(major)?,
        minor: parse_component(minor)?,
        patch: parse_component(patch)?,
    })
}

/// Total-order comparator returning `-1`, `0`, or `1`.
pub fn compare_semver(a: &str, b: &str) -> Result<i8, SemVerError> {
    let va = parse_semver(a)?;
    let vb = parse_semver(b)?;
    Ok(match va.cmp(&vb) {
        core::cmp::Ordering::Less => -1,
        core::cmp::Ordering::Equal => 0,
        core::cmp::Ordering::Greater => 1,
    })
}

/// Evaluate whether an OTA upgrade from `current` to `target` is compatible.
pub fn check_ota_upgrade(
    current: &str,
    target: &str,
    policy: UpgradePolicy,
) -> Result<UpgradeCompatibility, SemVerError> {
    let cur = parse_semver(current)?;
    let tgt = parse_semver(target)?;
    if cur == tgt {
        return Ok(UpgradeCompatibility::AlreadyInstalled);
    }
    if tgt < cur && !policy.allow_downgrade {
        return Ok(UpgradeCompatibility::DowngradeBlocked);
    }
    if tgt.major > cur.major && !policy.allow_major_jump {
        return Ok(UpgradeCompatibility::MajorJumpBlocked);
    }
    Ok(UpgradeCompatibility::Compatible)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_valid_and_rejects_malformed() {
        assert_eq!(
            parse_semver("1.2.3"),
            Ok(SemVer {
                major: 1,
                minor: 2,
                patch: 3
            })
        );
        assert_eq!(
            parse_semver("0.0.0"),
            Ok(SemVer {
                major: 0,
                minor: 0,
                patch: 0
            })
        );
        assert_eq!(parse_semver(""), Err(SemVerError::Empty));
        assert_eq!(parse_semver("1.2"), Err(SemVerError::InvalidFormat));
        assert_eq!(parse_semver("1.2.3.4"), Err(SemVerError::InvalidFormat));
        assert_eq!(parse_semver("01.2.3"), Err(SemVerError::LeadingZero));
        assert_eq!(parse_semver("1.-2.3"), Err(SemVerError::InvalidNumber));
    }

    #[test]
    fn total_order_and_ota_compatibility() {
        assert_eq!(compare_semver("1.2.3", "1.2.4"), Ok(-1));
        assert_eq!(compare_semver("2.0.0", "1.9.9"), Ok(1));
        assert_eq!(compare_semver("1.2.3", "1.2.3"), Ok(0));

        let strict = UpgradePolicy::default();
        assert_eq!(
            check_ota_upgrade("1.2.3", "1.2.3", strict),
            Ok(UpgradeCompatibility::AlreadyInstalled)
        );
        assert_eq!(
            check_ota_upgrade("1.2.3", "1.3.0", strict),
            Ok(UpgradeCompatibility::Compatible)
        );
        assert_eq!(
            check_ota_upgrade("1.2.3", "1.2.0", strict),
            Ok(UpgradeCompatibility::DowngradeBlocked)
        );
        assert_eq!(
            check_ota_upgrade("1.2.3", "2.0.0", strict),
            Ok(UpgradeCompatibility::MajorJumpBlocked)
        );

        let permissive = UpgradePolicy {
            allow_downgrade: true,
            allow_major_jump: true,
        };
        assert_eq!(
            check_ota_upgrade("1.2.3", "1.2.0", permissive),
            Ok(UpgradeCompatibility::Compatible)
        );
        assert_eq!(
            check_ota_upgrade("1.2.3", "2.0.0", permissive),
            Ok(UpgradeCompatibility::Compatible)
        );
    }
}
