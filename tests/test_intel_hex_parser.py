"""Unit tests for Intel HEX record parser and encoder."""

import pytest

from swarm_net.intel_hex_parser import RecordType, encode_record, parse_record


def test_parse_and_encode_data_record() -> None:
    line = ":10010000214601360121470136007EFE09D2190140"
    rec = parse_record(line)
    assert rec.byte_count == 16
    assert rec.address == 0x0100
    assert rec.record_type is RecordType.DATA
    assert encode_record(rec.address, rec.record_type, rec.data) == line


def test_parse_eof_and_extended_linear_address() -> None:
    ela = parse_record(":020000040800F2")
    assert ela.record_type is RecordType.EXTENDED_LINEAR_ADDRESS
    assert ela.data == b"\x08\x00"
    eof = parse_record(":00000001FF")
    assert eof.record_type is RecordType.END_OF_FILE
    assert eof.data == b""


@pytest.mark.parametrize(
    "bad_line",
    [
        "00000001FF",
        ":00000001",
        ":00000001ZZ",
        ":00000001FE",
        ":00000009F7",
    ],
)
def test_reject_invalid_records(bad_line: str) -> None:
    with pytest.raises(ValueError):
        parse_record(bad_line)
