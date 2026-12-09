from dataclasses import dataclass

MAX_PAYLOAD_LEN = 255


@dataclass(frozen=True)
class MavlinkFrameHeader:
    seq: int
    sys_id: int
    comp_id: int
    msg_id: int


@dataclass
class MavlinkSeqTracker:
    last_seq: int | None = None
    total_gaps: int = 0

    def record(self, seq: int) -> int:
        gap = 0 if self.last_seq is None else ((seq - self.last_seq) & 0xFF) - 1
        gap = max(0, gap)
        self.last_seq = seq
        self.total_gaps += gap
        return gap


def crc16_mcrf4xx(data: bytes, crc_extra: int | None = None) -> int:
    crc = 0xFFFF
    stream = data if crc_extra is None else data + bytes([crc_extra & 0xFF])
    for b in stream:
        tmp = (b ^ (crc & 0xFF)) & 0xFF
        tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode_mavlink_frame(hdr: MavlinkFrameHeader, payload: bytes, crc_extra: int) -> bytes:
    if not payload or len(payload) > MAX_PAYLOAD_LEN:
        raise ValueError(f"invalid payload length: {len(payload)}")
    body = bytes([len(payload), hdr.seq & 0xFF, hdr.sys_id & 0xFF, hdr.comp_id & 0xFF])
    body += (hdr.msg_id & 0xFFFF).to_bytes(2, "little") + payload
    return body + crc16_mcrf4xx(body, crc_extra).to_bytes(2, "little")


def verify_mavlink_frame(
    frame: bytes, crc_extra: int, tracker: MavlinkSeqTracker
) -> tuple[MavlinkFrameHeader, bytes, int]:
    if len(frame) < 9:
        raise ValueError(f"frame too short: {len(frame)}")
    body, actual = frame[:-2], int.from_bytes(frame[-2:], "little")
    expected = crc16_mcrf4xx(body, crc_extra)
    if actual != expected:
        raise ValueError(f"crc mismatch: expected {expected:#06x}, got {actual:#06x}")
    hdr = MavlinkFrameHeader(body[1], body[2], body[3], int.from_bytes(body[4:6], "little"))
    return hdr, body[6:], tracker.record(hdr.seq)
