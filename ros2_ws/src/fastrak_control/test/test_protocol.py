import pytest

from fastrak_control.protocol import (
    FRAME_SIZE,
    TYPE_DRIVE,
    TYPE_TELEMETRY,
    FrameScanner,
    Packet,
    decode,
    encode,
)

# Byte-for-byte fixtures shared with the firmware's native test suite
# (firmware/test/test_protocol/test_protocol.cpp). The wire format has two
# independent implementations; these pin them together so changing one alone
# fails a test rather than silently breaking the link.
GOLDEN_DRIVE = bytes(
    [0x46, 0x54, 0x01, 0x01, 0x34, 0x12, 0xBF, 0xFE, 0x8E, 0x02, 0x01, 0x07, 0xE2, 0x14]
)
GOLDEN_TELEMETRY = bytes(
    [0x46, 0x54, 0x01, 0x81, 0xEF, 0xBE, 0xE8, 0x03, 0x18, 0xFC, 0x05, 0x2A, 0xD9, 0x5A]
)


def test_golden_drive_frame():
    assert encode(Packet(TYPE_DRIVE, 0x1234, -321, 654, flags=0x01, aux=0x07)) == GOLDEN_DRIVE


def test_golden_telemetry_frame():
    assert (
        encode(Packet(TYPE_TELEMETRY, 0xBEEF, 1000, -1000, flags=0x05, aux=0x2A))
        == GOLDEN_TELEMETRY
    )


def test_round_trip():
    packet = Packet(TYPE_DRIVE, 42, -321, 654, flags=1, aux=7)
    frame = encode(packet)
    assert len(frame) == FRAME_SIZE
    assert decode(frame) == packet


def test_encode_clamps_out_of_range_commands():
    packet = decode(encode(Packet(TYPE_DRIVE, 1, 5000, -5000)))
    assert packet.left == 1000
    assert packet.right == -1000


def test_crc_rejects_corruption():
    frame = bytearray(encode(Packet(TYPE_DRIVE, 1, 1, 2)))
    frame[6] ^= 0x01
    with pytest.raises(ValueError):
        decode(bytes(frame))


def test_rejects_bad_magic_and_version():
    frame = bytearray(encode(Packet(TYPE_DRIVE, 1, 0, 0)))
    frame[1] = ord("X")
    with pytest.raises(ValueError):
        decode(bytes(frame))

    frame = bytearray(encode(Packet(TYPE_DRIVE, 1, 0, 0)))
    frame[2] = 99
    with pytest.raises(ValueError):
        decode(bytes(frame))


def test_scanner_recovers_after_noise():
    p = Packet(TYPE_DRIVE, 9, 10, -10)
    scanner = FrameScanner()
    out = scanner.feed(b"\x00\xffjunk" + encode(p))
    assert out == [p]


@pytest.mark.parametrize("split", range(FRAME_SIZE))
def test_scanner_survives_every_chunk_boundary(split):
    """A read that lands mid-frame must not cost us the frame.

    Regression: a buffer ending on the first magic byte used to be discarded
    wholesale, silently dropping the frame that followed.
    """
    p = Packet(TYPE_DRIVE, 7, 100, -100)
    frame = encode(p)
    scanner = FrameScanner()
    out = scanner.feed(frame[:split]) + scanner.feed(frame[split:])
    assert out == [p]


def test_scanner_returns_multiple_frames_in_one_read():
    a = Packet(TYPE_DRIVE, 1, 5, 6)
    b = Packet(TYPE_DRIVE, 2, 7, 8)
    scanner = FrameScanner()
    assert scanner.feed(encode(a) + encode(b)) == [a, b]


def test_scanner_recovers_frame_hidden_behind_a_corrupt_one():
    good = Packet(TYPE_DRIVE, 3, 11, 12)
    corrupt = bytearray(encode(Packet(TYPE_DRIVE, 4, 13, 14)))
    corrupt[8] ^= 0xFF  # break the CRC without disturbing the magic
    scanner = FrameScanner()
    assert scanner.feed(bytes(corrupt) + encode(good)) == [good]
