//! Intel HEX firmware-image record parser and encoder.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordType {
    Data = 0x00,
    EndOfFile = 0x01,
    ExtendedSegmentAddress = 0x02,
    StartSegmentAddress = 0x03,
    ExtendedLinearAddress = 0x04,
    StartLinearAddress = 0x05,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IntelHexRecord {
    pub byte_count: u8,
    pub address: u16,
    pub record_type: RecordType,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IntelHexError {
    MissingStartCode,
    InvalidLength,
    InvalidHex,
    UnknownRecordType(u8),
    ChecksumMismatch { expected: u8, actual: u8 },
    DataTooLong,
}

/// Compute Intel HEX two's-complement checksum over raw record bytes.
pub fn compute_checksum(bytes: &[u8]) -> u8 {
    let sum = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    (!sum).wrapping_add(1)
}

fn parse_record_type(code: u8) -> Result<RecordType, IntelHexError> {
    match code {
        0x00 => Ok(RecordType::Data),
        0x01 => Ok(RecordType::EndOfFile),
        0x02 => Ok(RecordType::ExtendedSegmentAddress),
        0x03 => Ok(RecordType::StartSegmentAddress),
        0x04 => Ok(RecordType::ExtendedLinearAddress),
        0x05 => Ok(RecordType::StartLinearAddress),
        _ => Err(IntelHexError::UnknownRecordType(code)),
    }
}

fn decode_hex_bytes(hex: &str) -> Result<Vec<u8>, IntelHexError> {
    if hex.len() % 2 != 0 {
        return Err(IntelHexError::InvalidLength);
    }
    (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).map_err(|_| IntelHexError::InvalidHex))
        .collect()
}

/// Parse a single Intel HEX record line (`:...`) and verify its checksum.
pub fn parse_record(line: &str) -> Result<IntelHexRecord, IntelHexError> {
    let trimmed = line.trim();
    let body = trimmed
        .strip_prefix(':')
        .ok_or(IntelHexError::MissingStartCode)?;
    if body.len() < 10 {
        return Err(IntelHexError::InvalidLength);
    }
    let raw = decode_hex_bytes(body)?;
    let byte_count = raw[0];
    if raw.len() != 5 + usize::from(byte_count) {
        return Err(IntelHexError::InvalidLength);
    }
    let expected = compute_checksum(&raw[..raw.len() - 1]);
    let actual = raw[raw.len() - 1];
    if expected != actual {
        return Err(IntelHexError::ChecksumMismatch { expected, actual });
    }
    Ok(IntelHexRecord {
        byte_count,
        address: u16::from_be_bytes([raw[1], raw[2]]),
        record_type: parse_record_type(raw[3])?,
        data: raw[4..raw.len() - 1].to_vec(),
    })
}

/// Encode an Intel HEX record into a `:`-prefixed uppercase hex line.
pub fn encode_record(
    address: u16,
    record_type: RecordType,
    data: &[u8],
) -> Result<String, IntelHexError> {
    let byte_count = u8::try_from(data.len()).map_err(|_| IntelHexError::DataTooLong)?;
    let [hi, lo] = address.to_be_bytes();
    let mut raw = Vec::with_capacity(4 + data.len());
    raw.extend_from_slice(&[byte_count, hi, lo, record_type as u8]);
    raw.extend_from_slice(data);
    let checksum = compute_checksum(&raw);
    let mut out = String::with_capacity(1 + (raw.len() + 1) * 2);
    out.push(':');
    for b in raw.into_iter().chain(std::iter::once(checksum)) {
        out.push_str(&format!("{b:02X}"));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_encode_data_record() {
        let line = ":10010000214601360121470136007EFE09D2190140";
        let rec = parse_record(line).expect("valid data record");
        assert_eq!(rec.byte_count, 16);
        assert_eq!(rec.address, 0x0100);
        assert_eq!(rec.record_type, RecordType::Data);
        assert_eq!(
            encode_record(rec.address, rec.record_type, &rec.data).unwrap(),
            line
        );
    }

    #[test]
    fn parse_eof_and_extended_linear_address() {
        let ela = parse_record(":020000040800F2").expect("valid ELA");
        assert_eq!(ela.record_type, RecordType::ExtendedLinearAddress);
        assert_eq!(ela.data, vec![0x08, 0x00]);
        let eof = parse_record(":00000001FF").expect("valid EOF");
        assert_eq!(eof.record_type, RecordType::EndOfFile);
        assert!(eof.data.is_empty());
    }

    #[test]
    fn reject_invalid_records() {
        assert_eq!(
            parse_record("00000001FF"),
            Err(IntelHexError::MissingStartCode)
        );
        assert_eq!(parse_record(":00000001"), Err(IntelHexError::InvalidLength));
        assert_eq!(parse_record(":00000001ZZ"), Err(IntelHexError::InvalidHex));
        assert_eq!(
            parse_record(":00000001FE"),
            Err(IntelHexError::ChecksumMismatch {
                expected: 0xFF,
                actual: 0xFE
            })
        );
        assert_eq!(
            parse_record(":00000009F7"),
            Err(IntelHexError::UnknownRecordType(0x09))
        );
    }
}
