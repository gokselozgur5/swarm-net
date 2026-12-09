"""XOR parity-block forward error correction for lossy swarm mesh packets."""

from __future__ import annotations


def _xor_into(dst: bytearray, src: bytes) -> None:
    for i, b in enumerate(src):
        dst[i] ^= b


def encode_parity(packets: list[bytes], packet_len: int) -> bytes:
    """Encode a single XOR parity packet across all data packets in the block."""
    if not packets or packet_len <= 0:
        raise ValueError("empty block or non-positive packet_len")
    if any(len(p) != packet_len for p in packets):
        raise ValueError("packet length mismatch")
    parity = bytearray(packet_len)
    for pkt in packets:
        _xor_into(parity, pkt)
    return bytes(parity)


def recover_packet(
    packets: list[bytes | None], parity: bytes, packet_len: int
) -> tuple[int, bytes]:
    """Recover a single missing packet given remaining packets and parity."""
    if not packets or packet_len <= 0:
        raise ValueError("empty block or non-positive packet_len")
    if len(parity) != packet_len:
        raise ValueError("parity length mismatch")
    missing_idx: int | None = None
    recovered = bytearray(parity)
    for idx, pkt in enumerate(packets):
        if pkt is None:
            if missing_idx is not None:
                raise ValueError("multiple missing packets")
            missing_idx = idx
        elif len(pkt) != packet_len:
            raise ValueError("packet length mismatch")
        else:
            _xor_into(recovered, pkt)
    if missing_idx is None:
        raise ValueError("no missing packet to recover")
    return missing_idx, bytes(recovered)
