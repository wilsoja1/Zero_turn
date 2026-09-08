"""Fixed-size command/telemetry protocol shared with the STM32 alpha firmware."""

from __future__ import annotations

import dataclasses
import struct

MAGIC = b"FT"
VERSION = 1
TYPE_DRIVE = 0x01
TYPE_TELEMETRY = 0x81
FLAG_ARM = 0x01

STATUS_ARMED = 0x01
STATUS_ESTOP = 0x02
STATUS_WATCHDOG = 0x04

_BODY = struct.Struct("<2sBBHhhBB")
_FRAME = struct.Struct("<2sBBHhhBBH")
FRAME_SIZE = _FRAME.size


@dataclasses.dataclass(frozen=True)
class Packet:
    packet_type: int
    sequence: int
    left: int
    right: int
    flags: int = 0
    aux: int = 0


def crc16_ccitt(data: bytes, initial: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, xorout=0."""
    crc = initial
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(packet: Packet) -> bytes:
    left = max(-1000, min(1000, int(packet.left)))
    right = max(-1000, min(1000, int(packet.right)))
    body = _BODY.pack(
        MAGIC,
        VERSION,
        packet.packet_type & 0xFF,
        packet.sequence & 0xFFFF,
        left,
        right,
        packet.flags & 0xFF,
        packet.aux & 0xFF,
    )
    return body + struct.pack("<H", crc16_ccitt(body))


def decode(frame: bytes) -> Packet:
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"expected {FRAME_SIZE} bytes, got {len(frame)}")
    magic, version, packet_type, sequence, left, right, flags, aux, rx_crc = _FRAME.unpack(frame)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if version != VERSION:
        raise ValueError(f"unsupported protocol version {version}")
    expected = crc16_ccitt(frame[:-2])
    if rx_crc != expected:
        raise ValueError("bad CRC")
    return Packet(packet_type, sequence, left, right, flags, aux)


class FrameScanner:
    """Extract fixed-size frames from an arbitrary serial byte stream."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[Packet]:
        self._buf.extend(data)
        out: list[Packet] = []
        while True:
            idx = self._buf.find(MAGIC)
            if idx < 0:
                # A trailing partial magic may be the head of the next frame:
                # discarding it costs the whole frame behind it when a read
                # happens to split the stream mid-magic.
                tail = len(MAGIC) - 1
                if tail and self._buf[-tail:] == MAGIC[:tail]:
                    del self._buf[:-tail]
                else:
                    self._buf.clear()
                break
            if idx:
                del self._buf[:idx]
            if len(self._buf) < FRAME_SIZE:
                break
            candidate = bytes(self._buf[:FRAME_SIZE])
            try:
                packet = decode(candidate)
            except ValueError:
                del self._buf[0]
                continue
            out.append(packet)
            del self._buf[:FRAME_SIZE]
        return out
