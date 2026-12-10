//! Hamming(7,4) single-bit-error-correcting nibble codec for noisy RF telemetry headers.
//!
//! Bit layout (1-indexed positions 1..=7 mapped to bits 0..=6 of a `u8` codeword):
//! - Bit 0 (pos 1): parity p1 (covers pos 1, 3, 5, 7 -> bits 0, 2, 4, 6)
//! - Bit 1 (pos 2): parity p2 (covers pos 2, 3, 6, 7 -> bits 1, 2, 5, 6)
//! - Bit 2 (pos 3): data d0 (nibble bit 0)
//! - Bit 3 (pos 4): parity p4 (covers pos 4, 5, 6, 7 -> bits 3, 4, 5, 6)
//! - Bit 4 (pos 5): data d1 (nibble bit 1)
//! - Bit 5 (pos 6): data d2 (nibble bit 2)
//! - Bit 6 (pos 7): data d3 (nibble bit 3)

/// Maximum valid 4-bit data nibble value.
pub const MAX_NIBBLE: u8 = 0x0F;

/// Maximum valid 7-bit Hamming(7,4) codeword value.
pub const MAX_CODEWORD: u8 = 0x7F;

/// Errors returned by Hamming(7,4) encoding and decoding operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HammingError {
    /// Input nibble exceeds 4-bit range (> 15).
    NibbleOutOfRange(u8),
    /// Input codeword exceeds 7-bit range (> 127).
    CodewordOutOfRange(u8),
}

/// Result of decoding a 7-bit Hamming(7,4) codeword.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HammingDecodeResult {
    /// Decoded 4-bit data nibble (0..=15).
    pub nibble: u8,
    /// 3-bit syndrome (0 means no error; 1..=7 is the 1-indexed flipped bit position).
    pub syndrome: u8,
    /// Whether a single-bit error was detected and corrected.
    pub corrected: bool,
}

/// Validates that `nibble` fits in 4 bits (`0..=15`).
pub fn validate_nibble(nibble: u8) -> Result<u8, HammingError> {
    if nibble > MAX_NIBBLE {
        return Err(HammingError::NibbleOutOfRange(nibble));
    }
    Ok(nibble)
}

/// Validates that `codeword` fits in 7 bits (`0..=127`).
pub fn validate_codeword(codeword: u8) -> Result<u8, HammingError> {
    if codeword > MAX_CODEWORD {
        return Err(HammingError::CodewordOutOfRange(codeword));
    }
    Ok(codeword)
}

/// Encodes a 4-bit data nibble (`0..=15`) into a 7-bit Hamming(7,4) codeword (`0..=127`).
pub fn encode_nibble(nibble: u8) -> Result<u8, HammingError> {
    let n = validate_nibble(nibble)?;
    let d0 = n & 1;
    let d1 = (n >> 1) & 1;
    let d2 = (n >> 2) & 1;
    let d3 = (n >> 3) & 1;

    let p1 = d0 ^ d1 ^ d3;
    let p2 = d0 ^ d2 ^ d3;
    let p4 = d1 ^ d2 ^ d3;

    Ok(p1 | (p2 << 1) | (d0 << 2) | (p4 << 3) | (d1 << 4) | (d2 << 5) | (d3 << 6))
}

/// Decodes a 7-bit Hamming(7,4) codeword (`0..=127`), correcting any single-bit flip.
pub fn decode_codeword(codeword: u8) -> Result<HammingDecodeResult, HammingError> {
    let cw = validate_codeword(codeword)?;

    let s1 = ((cw >> 0) ^ (cw >> 2) ^ (cw >> 4) ^ (cw >> 6)) & 1;
    let s2 = ((cw >> 1) ^ (cw >> 2) ^ (cw >> 5) ^ (cw >> 6)) & 1;
    let s4 = ((cw >> 3) ^ (cw >> 4) ^ (cw >> 5) ^ (cw >> 6)) & 1;
    let syndrome = s1 | (s2 << 1) | (s4 << 2);

    let corrected = syndrome != 0;
    let fixed = if corrected {
        cw ^ (1 << (syndrome - 1))
    } else {
        cw
    };

    let d0 = (fixed >> 2) & 1;
    let d1 = (fixed >> 4) & 1;
    let d2 = (fixed >> 5) & 1;
    let d3 = (fixed >> 6) & 1;
    let nibble = d0 | (d1 << 1) | (d2 << 2) | (d3 << 3);

    Ok(HammingDecodeResult {
        nibble,
        syndrome,
        corrected,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_all_nibbles_no_error() {
        for nibble in 0..=MAX_NIBBLE {
            let cw = encode_nibble(nibble).expect("valid nibble");
            assert!(cw <= MAX_CODEWORD);
            let res = decode_codeword(cw).expect("valid codeword");
            assert_eq!(res.nibble, nibble);
            assert_eq!(res.syndrome, 0);
            assert!(!res.corrected);
        }
    }

    #[test]
    fn corrects_every_single_bit_flip() {
        for nibble in 0..=MAX_NIBBLE {
            let cw = encode_nibble(nibble).expect("valid nibble");
            for bit in 0..7u8 {
                let corrupted = cw ^ (1 << bit);
                let res = decode_codeword(corrupted).expect("valid corrupted codeword");
                assert_eq!(res.nibble, nibble);
                assert_eq!(res.syndrome, bit + 1);
                assert!(res.corrected);
            }
        }
    }

    #[test]
    fn rejects_out_of_range_inputs() {
        assert_eq!(encode_nibble(16), Err(HammingError::NibbleOutOfRange(16)));
        assert_eq!(encode_nibble(255), Err(HammingError::NibbleOutOfRange(255)));
        assert_eq!(
            decode_codeword(128),
            Err(HammingError::CodewordOutOfRange(128))
        );
        assert_eq!(
            decode_codeword(255),
            Err(HammingError::CodewordOutOfRange(255))
        );
    }
}
