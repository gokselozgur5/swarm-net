//! Luhn mod-10 check-digit generator and validator for UAV asset IDs.

/// Category of UAV fleet or ground-control asset identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AssetTagKind {
    UavSerial,
    BatteryPack,
    OperatorTag,
}

/// Errors returned by Luhn mod-10 validation and generation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LuhnError {
    EmptyInput,
    NonDigitCharacter(char),
    TooShortForCheckDigit,
}

/// Validates that `digits` is non-empty and contains only ASCII decimal digits.
pub fn validate_digits(digits: &str) -> Result<(), LuhnError> {
    if digits.is_empty() {
        return Err(LuhnError::EmptyInput);
    }
    if let Some(ch) = digits.chars().find(|c| !c.is_ascii_digit()) {
        return Err(LuhnError::NonDigitCharacter(ch));
    }
    Ok(())
}
