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

/// Computes the Luhn mod-10 check digit (0..=9) for a numeric payload.
pub fn compute_check_digit(payload: &str) -> Result<u8, LuhnError> {
    validate_digits(payload)?;
    let sum: u32 = payload
        .bytes()
        .rev()
        .enumerate()
        .map(|(idx, b)| {
            let d = (b - b'0') as u32;
            if idx % 2 == 0 {
                let doubled = d * 2;
                if doubled > 9 {
                    doubled - 9
                } else {
                    doubled
                }
            } else {
                d
            }
        })
        .sum();
    Ok(((10 - (sum % 10)) % 10) as u8)
}

/// Appends the Luhn mod-10 check digit to `payload`.
pub fn append_check_digit(payload: &str) -> Result<String, LuhnError> {
    let check = compute_check_digit(payload)?;
    Ok(format!("{payload}{check}"))
}

/// Verifies that `full_id` has a valid trailing Luhn mod-10 check digit.
pub fn verify_check_digit(full_id: &str) -> Result<bool, LuhnError> {
    validate_digits(full_id)?;
    if full_id.len() < 2 {
        return Err(LuhnError::TooShortForCheckDigit);
    }
    let (payload, check_str) = full_id.split_at(full_id.len() - 1);
    let expected = compute_check_digit(payload)?;
    let actual = check_str.as_bytes()[0] - b'0';
    Ok(expected == actual)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_compute_and_append_known_vectors() {
        assert_eq!(compute_check_digit("7992739871").unwrap(), 3);
        assert_eq!(append_check_digit("7992739871").unwrap(), "79927398713");
        assert_eq!(verify_check_digit("79927398713").unwrap(), true);
        assert_eq!(verify_check_digit("79927398714").unwrap(), false);
    }

    #[test]
    fn test_asset_tag_kind_and_roundtrip() {
        let _kind = AssetTagKind::UavSerial;
        let tagged = append_check_digit("40021985").unwrap();
        assert!(verify_check_digit(&tagged).unwrap());
    }

    #[test]
    fn test_validation_errors() {
        assert_eq!(compute_check_digit(""), Err(LuhnError::EmptyInput));
        assert_eq!(
            compute_check_digit("12A4"),
            Err(LuhnError::NonDigitCharacter('A'))
        );
        assert_eq!(
            verify_check_digit("5"),
            Err(LuhnError::TooShortForCheckDigit)
        );
    }
}
