"""PackBits-style run-length codec for compact telemetry and occupancy grids."""

MAX_RUN_LEN = 128


class RleDecodeError(ValueError):
    """Raised when PackBits payload is truncated or exceeds max_output_bytes."""


def encode_packbits(data: bytes) -> bytes:
    """Encode raw bytes using PackBits run-length compression."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        run = 1
        while i + run < n and run < MAX_RUN_LEN and data[i + run] == data[i]:
            run += 1
        if run >= 2:
            out.extend((257 - run, data[i]))
            i += run
            continue
        start = i
        while i < n and (i - start) < MAX_RUN_LEN:
            if i + 1 < n and data[i] == data[i + 1]:
                break
            i += 1
        out.append(i - start - 1)
        out.extend(data[start:i])
    return bytes(out)


def decode_packbits(data: bytes, max_output_bytes: int) -> bytes:
    """Decode PackBits payload while enforcing max_output_bytes."""
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        header = data[i]
        i += 1
        if header < 128:
            count = header + 1
            if i + count > n:
                raise RleDecodeError("truncated literal run")
            if len(out) + count > max_output_bytes:
                raise RleDecodeError(f"output exceeds {max_output_bytes} bytes")
            out.extend(data[i : i + count])
            i += count
        elif header > 128:
            if i >= n:
                raise RleDecodeError("truncated repeat run")
            count = 257 - header
            if len(out) + count > max_output_bytes:
                raise RleDecodeError(f"output exceeds {max_output_bytes} bytes")
            out.extend([data[i]] * count)
            i += 1
    return bytes(out)
