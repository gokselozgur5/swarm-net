//! LEB128 unsigned varint and Protobuf ZigZag signed-integer telemetry codec.

pub const MAX_VARINT64_BYTES: usize = 10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodecError {
    TruncatedStream,
    VarintOverflow,
}

pub(crate) fn check_varint_step(index: usize, byte: u8) -> Result<(), CodecError> {
    if index >= MAX_VARINT64_BYTES {
        return Err(CodecError::VarintOverflow);
    }
    if index == MAX_VARINT64_BYTES - 1 && (byte > 0x01) {
        return Err(CodecError::VarintOverflow);
    }
    Ok(())
}

pub fn encode_varint_u64(mut value: u64) -> Vec<u8> {
    let mut out = Vec::with_capacity(MAX_VARINT64_BYTES);
    loop {
        let mut byte = (value & 0x7f) as u8;
        value >>= 7;
        if value != 0 {
            byte |= 0x80;
        }
        out.push(byte);
        if value == 0 {
            break;
        }
    }
    out
}

pub fn decode_varint_u64(bytes: &[u8]) -> Result<(u64, usize), CodecError> {
    let mut result: u64 = 0;
    for (idx, &byte) in bytes.iter().enumerate() {
        check_varint_step(idx, byte)?;
        result |= ((byte & 0x7f) as u64) << (idx * 7);
        if (byte & 0x80) == 0 {
            return Ok((result, idx + 1));
        }
    }
    Err(CodecError::TruncatedStream)
}

pub fn encode_zigzag_i64(value: i64) -> u64 {
    ((value << 1) ^ (value >> 63)) as u64
}

pub fn decode_zigzag_u64(encoded: u64) -> i64 {
    ((encoded >> 1) as i64) ^ (-((encoded & 1) as i64))
}

pub fn encode_signed_varint(value: i64) -> Vec<u8> {
    encode_varint_u64(encode_zigzag_i64(value))
}

pub fn decode_signed_varint(bytes: &[u8]) -> Result<(i64, usize), CodecError> {
    let (raw, used) = decode_varint_u64(bytes)?;
    Ok((decode_zigzag_u64(raw), used))
}
