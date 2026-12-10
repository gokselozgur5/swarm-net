//! Crockford Base32 u64 encoder and decoder for mission/drone IDs.

/// Crockford Base32 encoding alphabet (excludes I, L, O, U).
pub const ALPHABET: &[u8; 32] = b"0123456789ABCDEFGHJKMNPQRSTVWXYZ";

/// Extended Crockford mod-37 check-symbol alphabet.
pub const CHECK_ALPHABET: &[u8; 37] = b"0123456789ABCDEFGHJKMNPQRSTVWXYZ*~$=U";

/// Errors returned during Crockford Base32 decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Base32Error {
    EmptyInput,
    InvalidChar(char),
    Overflow,
    InvalidCheckSymbol { expected: char, actual: char },
}

/// Configuration for Crockford Base32 encoding and decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CrockfordConfig {
    pub with_check_symbol: bool,
    pub group_size: usize,
}

/// Map a single Crockford Base32 character (with I/L->1, O->0) to 0..31.
pub fn decode_char(c: char) -> Result<u8, Base32Error> {
    match c.to_ascii_uppercase() {
        '0' | 'O' => Ok(0),
        '1' | 'I' | 'L' => Ok(1),
        '2'..='9' => Ok((c as u8) - b'0'),
        'A'..='H' => Ok((c.to_ascii_uppercase() as u8) - b'A' + 10),
        'J' | 'K' => Ok((c.to_ascii_uppercase() as u8) - b'J' + 18),
        'M' | 'N' => Ok((c.to_ascii_uppercase() as u8) - b'M' + 20),
        'P'..='T' => Ok((c.to_ascii_uppercase() as u8) - b'P' + 22),
        'V'..='Z' => Ok((c.to_ascii_uppercase() as u8) - b'V' + 27),
        _ => Err(Base32Error::InvalidChar(c)),
    }
}
