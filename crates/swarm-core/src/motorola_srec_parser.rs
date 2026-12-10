//! Motorola S-record (S0/S1/S2/S3/S7/S8/S9) parser and encoder.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SrecType {
    S0,
    S1,
    S2,
    S3,
    S7,
    S8,
    S9,
}

impl SrecType {
    pub fn from_char(c: char) -> Result<Self, SrecError> {
        match c {
            '0' => Ok(Self::S0),
            '1' => Ok(Self::S1),
            '2' => Ok(Self::S2),
            '3' => Ok(Self::S3),
            '7' => Ok(Self::S7),
            '8' => Ok(Self::S8),
            '9' => Ok(Self::S9),
            _ => Err(SrecError::InvalidType),
        }
    }

    pub fn addr_len(self) -> usize {
        match self {
            Self::S0 | Self::S1 | Self::S9 => 2,
            Self::S2 | Self::S8 => 3,
            Self::S3 | Self::S7 => 4,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SrecRecord {
    pub record_type: SrecType,
    pub address: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SrecError {
    MissingStart,
    InvalidType,
    InvalidHex,
    LengthMismatch,
    BadChecksum,
}

pub fn compute_srec_checksum(bytes: &[u8]) -> u8 {
    let sum: u8 = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    !sum
}

fn decode_hex_bytes(hex: &str) -> Result<Vec<u8>, SrecError> {
    if hex.len() % 2 != 0 {
        return Err(SrecError::LengthMismatch);
    }
    (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).map_err(|_| SrecError::InvalidHex))
        .collect()
}

pub fn parse_srec_line(line: &str) -> Result<SrecRecord, SrecError> {
    let s = line.trim();
    if !s.starts_with('S') || s.len() < 4 {
        return Err(SrecError::MissingStart);
    }
    let rec_type = SrecType::from_char(s.chars().nth(1).unwrap_or(' '))?;
    let raw = decode_hex_bytes(&s[2..])?;
    let count = *raw.first().ok_or(SrecError::LengthMismatch)? as usize;
    let addr_len = rec_type.addr_len();
    if raw.len() != count + 1 || count < addr_len + 1 {
        return Err(SrecError::LengthMismatch);
    }
    let expected = compute_srec_checksum(&raw[..raw.len() - 1]);
    if raw[raw.len() - 1] != expected {
        return Err(SrecError::BadChecksum);
    }
    let address = raw[1..1 + addr_len]
        .iter()
        .fold(0u32, |acc, &b| (acc << 8) | b as u32);
    let data = raw[1 + addr_len..raw.len() - 1].to_vec();
    Ok(SrecRecord {
        record_type: rec_type,
        address,
        data,
    })
}

pub fn format_srec_line(record: &SrecRecord) -> String {
    let addr_len = record.record_type.addr_len();
    let count = (addr_len + record.data.len() + 1) as u8;
    let mut body = Vec::with_capacity(1 + addr_len + record.data.len());
    body.push(count);
    for shift in (0..addr_len).rev() {
        body.push(((record.address >> (shift * 8)) & 0xFF) as u8);
    }
    body.extend_from_slice(&record.data);
    let csum = compute_srec_checksum(&body);
    let type_ch = match record.record_type {
        SrecType::S0 => '0',
        SrecType::S1 => '1',
        SrecType::S2 => '2',
        SrecType::S3 => '3',
        SrecType::S7 => '7',
        SrecType::S8 => '8',
        SrecType::S9 => '9',
    };
    let mut out = format!("S{type_ch}");
    for b in body.iter().chain(std::iter::once(&csum)) {
        out.push_str(&format!("{b:02X}"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_s1_s2_s3_and_terminators() {
        let cases = [
            (SrecType::S0, 0x0000, b"HDR".to_vec()),
            (SrecType::S1, 0x0100, vec![0x12, 0x34, 0x56]),
            (SrecType::S2, 0x010203, vec![0xAA, 0xBB]),
            (SrecType::S3, 0x08001000, vec![0xDE, 0xAD, 0xBE, 0xEF]),
            (SrecType::S7, 0x08000000, vec![]),
            (SrecType::S8, 0x010200, vec![]),
            (SrecType::S9, 0x0000, vec![]),
        ];
        for (rtype, addr, data) in cases {
            let rec = SrecRecord {
                record_type: rtype,
                address: addr,
                data: data.clone(),
            };
            let line = format_srec_line(&rec);
            let parsed = parse_srec_line(&line).expect("valid srec");
            assert_eq!(parsed, rec);
        }
    }

    #[test]
    fn rejects_malformed_lines() {
        assert_eq!(parse_srec_line("01030000FC"), Err(SrecError::MissingStart));
        assert_eq!(parse_srec_line("S4030000FC"), Err(SrecError::InvalidType));
        assert_eq!(parse_srec_line("S1030000ZZ"), Err(SrecError::InvalidHex));
        assert_eq!(
            parse_srec_line("S1040000FC"),
            Err(SrecError::LengthMismatch)
        );
        assert_eq!(parse_srec_line("S103000000"), Err(SrecError::BadChecksum));
    }
}
