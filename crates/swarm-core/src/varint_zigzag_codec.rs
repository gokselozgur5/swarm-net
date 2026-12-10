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
