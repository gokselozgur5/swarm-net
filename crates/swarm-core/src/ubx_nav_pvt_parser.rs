#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UbxError {
    BadSync,
    WrongClassId,
    WrongLength,
    BadChecksum,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UbxNavPvt {
    pub fix_type: u8,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub height_m: f64,
    pub gspeed_mps: f64,
}

pub fn fletcher8(data: &[u8]) -> (u8, u8) {
    let mut ck_a = 0u8;
    let mut ck_b = 0u8;
    for &b in data {
        ck_a = ck_a.wrapping_add(b);
        ck_b = ck_b.wrapping_add(ck_a);
    }
    (ck_a, ck_b)
}

pub fn validate_ubx_frame(frame: &[u8]) -> Result<&[u8], UbxError> {
    if frame.len() < 8 || frame[0] != 0xB5 || frame[1] != 0x62 {
        return Err(UbxError::BadSync);
    }
    if frame[2] != 0x01 || frame[3] != 0x07 {
        return Err(UbxError::WrongClassId);
    }
    let len = u16::from_le_bytes([frame[4], frame[5]]) as usize;
    if len != 92 || frame.len() != 8 + len {
        return Err(UbxError::WrongLength);
    }
    let (ck_a, ck_b) = fletcher8(&frame[2..6 + len]);
    if ck_a != frame[6 + len] || ck_b != frame[7 + len] {
        return Err(UbxError::BadChecksum);
    }
    Ok(&frame[6..6 + len])
}
