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

pub fn parse_nav_pvt(frame: &[u8]) -> Result<UbxNavPvt, UbxError> {
    let p = validate_ubx_frame(frame)?;
    let lon = i32::from_le_bytes(p[24..28].try_into().unwrap()) as f64 * 1e-7;
    let lat = i32::from_le_bytes(p[28..32].try_into().unwrap()) as f64 * 1e-7;
    let height_m = i32::from_le_bytes(p[32..36].try_into().unwrap()) as f64 * 1e-3;
    let gspeed_mps = i32::from_le_bytes(p[60..64].try_into().unwrap()) as f64 * 1e-3;
    Ok(UbxNavPvt {
        fix_type: p[20],
        lat_deg: lat,
        lon_deg: lon,
        height_m,
        gspeed_mps,
    })
}

pub fn encode_nav_pvt(nav: &UbxNavPvt) -> [u8; 100] {
    let mut frame = [0u8; 100];
    frame[0] = 0xB5;
    frame[1] = 0x62;
    frame[2] = 0x01;
    frame[3] = 0x07;
    frame[4..6].copy_from_slice(&92u16.to_le_bytes());
    frame[6 + 20] = nav.fix_type;
    frame[6 + 24..6 + 28].copy_from_slice(&(nav.lon_deg * 1e7).round().to_i32_le());
    frame[6 + 28..6 + 32].copy_from_slice(&(nav.lat_deg * 1e7).round().to_i32_le());
    frame[6 + 32..6 + 36].copy_from_slice(&(nav.height_m * 1e3).round().to_i32_le());
    frame[6 + 60..6 + 64].copy_from_slice(&(nav.gspeed_mps * 1e3).round().to_i32_le());
    let (ck_a, ck_b) = fletcher8(&frame[2..98]);
    frame[98] = ck_a;
    frame[99] = ck_b;
    frame
}

trait ToI32Le {
    fn to_i32_le(self) -> [u8; 4];
}

impl ToI32Le for f64 {
    fn to_i32_le(self) -> [u8; 4] {
        (self as i32).to_le_bytes()
    }
}
