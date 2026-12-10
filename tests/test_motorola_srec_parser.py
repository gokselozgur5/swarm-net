import pytest

from swarm_net.motorola_srec_parser import (
    SrecError,
    SrecRecord,
    SrecType,
    format_srec_line,
    parse_srec_line,
)


@pytest.mark.parametrize(
    ("rtype", "addr", "data"),
    [
        (SrecType.S0, 0x0000, b"HDR"),
        (SrecType.S1, 0x0100, b"\x12\x34\x56"),
        (SrecType.S2, 0x010203, b"\xaa\xbb"),
        (SrecType.S3, 0x08001000, b"\xde\xad\xbe\xef"),
        (SrecType.S7, 0x08000000, b""),
        (SrecType.S8, 0x010200, b""),
        (SrecType.S9, 0x0000, b""),
    ],
)
def test_roundtrip_all_record_types(rtype: SrecType, addr: int, data: bytes) -> None:
    rec = SrecRecord(rtype, addr, data)
    line = format_srec_line(rec)
    assert parse_srec_line(line) == rec


@pytest.mark.parametrize(
    ("line", "err_msg"),
    [
        ("01030000FC", "missing_start"),
        ("S4030000FC", "invalid_type"),
        ("S1030000ZZ", "invalid_hex"),
        ("S1040000FC", "length_mismatch"),
        ("S103000000", "bad_checksum"),
    ],
)
def test_rejects_malformed_lines(line: str, err_msg: str) -> None:
    with pytest.raises(SrecError, match=err_msg):
        parse_srec_line(line)
