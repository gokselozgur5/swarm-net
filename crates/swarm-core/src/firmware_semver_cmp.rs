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
