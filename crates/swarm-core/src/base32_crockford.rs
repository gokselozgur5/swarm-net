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

/// Encode a u64 into Crockford Base32 with optional check symbol and hyphen grouping.
pub fn encode(value: u64, cfg: CrockfordConfig) -> String {
    let mut digits = Vec::new();
    let mut n = value;
    loop {
        digits.push(ALPHABET[(n & 31) as usize] as char);
        n >>= 5;
        if n == 0 {
            break;
        }
    }
    digits.reverse();
    if cfg.with_check_symbol {
        digits.push(CHECK_ALPHABET[(value % 37) as usize] as char);
    }
    if cfg.group_size == 0 {
        return digits.into_iter().collect();
    }
    digits
        .chunks(cfg.group_size)
        .map(|c| c.iter().collect::<String>())
        .collect::<Vec<_>>()
        .join("-")
}

/// Decode a Crockford Base32 string (stripping hyphens, normalizing I/L/O) into u64.
pub fn decode(input: &str, with_check_symbol: bool) -> Result<u64, Base32Error> {
    let clean: Vec<char> = input.chars().filter(|&c| c != '-').collect();
    if clean.is_empty() || (with_check_symbol && clean.len() < 2) {
        return Err(Base32Error::EmptyInput);
    }
    let (body, check) = if with_check_symbol {
        (&clean[..clean.len() - 1], Some(clean[clean.len() - 1]))
    } else {
        (clean.as_slice(), None)
    };
    let mut acc: u64 = 0;
    for &c in body {
        let val = decode_char(c)? as u64;
        acc = acc.checked_shl(5).ok_or(Base32Error::Overflow)? | val;
    }
    if let Some(actual_raw) = check {
        let expected = CHECK_ALPHABET[(acc % 37) as usize] as char;
        let actual = actual_raw.to_ascii_uppercase();
        if actual != expected {
            return Err(Base32Error::InvalidCheckSymbol { expected, actual });
        }
    }
    Ok(acc)
}
