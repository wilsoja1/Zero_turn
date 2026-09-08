from fastrak_control.protocol import FRAME_SIZE, FrameScanner, Packet, TYPE_DRIVE, decode, encode


def test_round_trip():
    packet = Packet(TYPE_DRIVE, 42, -321, 654, flags=1, aux=7)
    frame = encode(packet)
    assert len(frame) == FRAME_SIZE
    assert decode(frame) == packet


def test_crc_rejects_corruption():
    frame = bytearray(encode(Packet(TYPE_DRIVE, 1, 1, 2)))
    frame[6] ^= 0x01
    try:
        decode(bytes(frame))
        assert False, "corrupt frame was accepted"
    except ValueError:
        pass


def test_scanner_recovers_after_noise():
    p = Packet(TYPE_DRIVE, 9, 10, -10)
    scanner = FrameScanner()
    out = scanner.feed(b"\x00\xffjunk" + encode(p))
    assert out == [p]
